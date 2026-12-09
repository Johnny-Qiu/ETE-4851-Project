"""Event 2 lane-filter race mode (LaneRace, lane_filter:=true) in native CoppeliaSim, rendered cameras (C5).

Same harness pattern as simulation/coppeliasim/runtime/race_heading_native.py (Codex): production race core in
Python, Lua plant stepped over ZMQ, rendered JPEG frames through the real LaneDetector (tile_seams=True, production
calibration). Differences: the core is LaneRace (wheels + IMU yaw + both cameras -> LaneFilter -> LaneSteer), the base
heading hold is OFF (as race_car.launch.py sets it with lane_filter:=true), and the steering command reaches the
plant after --steer-delay-s (the real car's IMU -> wheels loop delay is ~0.4-0.6 s; the plant itself has no delay
parameter, so the delay lives in this harness's command queue, not in Codex's plant). Speed uses Codex's 0.06 s.
The steering pull is the plant's drift scenario parameter, set from --pull-deg of virtual 4WS axle angle.

Not tested here: ROS transport, base_node, real camera exposure/transport latency (frames reach the core at their
render time unless --camera-latency-s), real IMU noise (the plant IMU is ideal), physical slope loads.

Run from the repo root in AGV-Lyrical (through simq, simulation/sim_queue/race_lane_job.sh):
    python3 simulation/sim_queue/race_lane_native.py --sim-host 192.168.86.53 \
        --scene simulation/coppeliasim/scenes/AGV_Race_28m84_6deg.ttt --speeds 1.0 --cases c0 --output out.json
"""

import argparse
from collections import Counter, deque
import hashlib
import io
import json
import math
import random
from pathlib import Path
import sys
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
for package in ('robot_navigation', 'robot_description', 'robot_hardware', 'robot_perception'):
    sys.path.insert(0, str(ROOT / 'ros2_ws/src' / package))

from robot_description.camera_geometry import calibrate_simulator_image  # noqa: E402
from robot_hardware.drive_model import DriveModel  # noqa: E402
from robot_hardware.odometry import WheelOdometry  # noqa: E402
from robot_navigation.calibration import profile  # noqa: E402
from robot_navigation import lane_filter as lane_filter_module  # noqa: E402
from robot_navigation.lane_filter import to_lane_frame  # noqa: E402
from robot_navigation.lane_race import LaneRace  # noqa: E402
from robot_navigation.parameters import render  # noqa: E402
from robot_navigation.race_geometry import (course_point, course_position, lane_from_truth,  # noqa: E402
                                            tire_reach_lower_bound)
from robot_perception.lane import CameraModel, LaneDetector, cv2  # noqa: E402

SPEED_DELAY_S = .06       # race_heading_native.py COMMAND_DELAY_S
START_GAP_M = .02
HALF_LANE = 1.524 / 2
# Hand-staging cases: (lateral offset m, yaw deg). The sim is deterministic, so the 3 runs per speed differ here.
CASES = {'c0': (0., 1.), 'c1': (.10, -1.), 'c2': (-.10, 2.), 'centre': (0., 0.)}


def windows_path(path):
    value = str(Path(path).resolve())
    if value.startswith('/mnt/') and len(value) > 7:
        return value[5].upper() + ':' + value[6:]
    return value


def quat_yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def rendered_lane(jpeg, model, detector):
    with Image.open(io.BytesIO(jpeg)) as native:
        calibrated = calibrate_simulator_image(native.convert('RGB'), model)
        image = np.ascontiguousarray(np.asarray(calibrated)[::-1, :, ::-1])   # bridge: bottom-up RGB -> upright BGR
    return detector.detect(image)


def truth_row(truth, course, geometry, pivot, footprint):
    pose = truth['pose']
    x, y, z, w = pose[3:]
    axes = ((1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)),
            (2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)),
            (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)))
    dots = [sum(a * b for a, b in zip(axis, course['tangent'])) for axis in axes]
    support = max(abs(px * axes[0][1] + py * axes[1][1]) for px, py in footprint)
    height = sum((p - o) * n for p, o, n in zip(pose[:3], course['origin'], course['normal']))
    return dict(t=truth['time'], s=course_position(course, pose[:3]), y=pose[1], height=height,
                reach=tire_reach_lower_bound(geometry, pivot, *dots), swept_edge=abs(pose[1]) + support,
                heading_deg=math.degrees(math.atan2(axes[0][1], dots[0])),
                speed=math.hypot(*truth['worldVelocity']), wz=truth['worldAngularVelocity'][2])


def weave(times, values, hysteresis):
    """Half peak-to-peak and period of an oscillation (mean removed); period from hysteresis zero crossings."""
    if len(values) < 10:
        return None, None, 0
    mean = sum(values) / len(values)
    crossings, side = [], 0
    for t, v in zip(times, values):
        d = v - mean
        if d > hysteresis and side <= 0:
            if side < 0:
                crossings.append(t)
            side = 1
        elif d < -hysteresis and side >= 0:
            if side > 0:
                crossings.append(t)
            side = -1
    period = 2 * (crossings[-1] - crossings[0]) / (len(crossings) - 1) if len(crossings) >= 3 else None
    return (max(values) - min(values)) / 2, period, len(crossings)


def entries(flags):
    count, previous = 0, False
    for flag in flags:
        if flag and not previous:
            count += 1
        previous = flag
    return count


def lag_s(times, command, response, max_lag_s=1.2, dt=.04):
    """Lag (s) maximising the correlation of response(t + lag) with command(t), both resampled at dt."""
    if len(times) < 50:
        return None
    t0, t1 = times[0], times[-1]
    grid = [t0 + i * dt for i in range(int((t1 - t0) / dt))]

    def resample(values):
        out, j = [], 0
        for t in grid:
            while j + 1 < len(times) and times[j + 1] <= t:
                j += 1
            out.append(values[j])
        return out

    c, r = resample(command), resample(response)
    best = (None, -2.)
    for k in range(int(max_lag_s / dt) + 1):
        a, b = c[:len(c) - k], r[k:]
        if len(a) < 30:
            break
        ma, mb = sum(a) / len(a), sum(b) / len(b)
        sa = math.sqrt(sum((x - ma) ** 2 for x in a))
        sb = math.sqrt(sum((x - mb) ** 2 for x in b))
        if sa < 1e-9 or sb < 1e-9:
            continue
        rho = sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb)
        if rho > best[1]:
            best = (k * dt, rho)
    return best[0]


def leg_metrics(ticks, frames, states, skip_s):
    rows = [r for r in ticks if r['state'] in states and r['truth'] is not None]
    if not rows:
        return None
    t_start = rows[0]['t']
    moving = [r for r in rows if r['state'] == states[0]]
    settled = [r for r in moving if r['t'] - t_start >= skip_s]
    ys = [r['truth']['y'] for r in rows]
    hd = [r['truth']['heading_deg'] for r in settled]
    amp, period, crossings = weave([r['t'] for r in settled], hd, .3)
    leg_frames = [f for f in frames if t_start <= f['t'] <= rows[-1]['t']]
    per_cam = {}
    for cam in ('front', 'rear'):
        cf = [f for f in leg_frames if f['camera'] == cam]
        errs = sorted(abs(f['err']) for f in cf if f['valid'] and f['err'] is not None)
        per_cam[cam] = dict(frames=len(cf), valid=sum(f['valid'] for f in cf),
                            filter_accepted=sum(f['result'] == 'accepted' for f in cf),
                            filter_rejected=sum(f['result'] == 'rejected' for f in cf),
                            filter_reacquired=sum(f['result'] == 'reacquired' for f in cf),
                            neighbour_lane_frames=sum(f['valid'] and f['err'] is not None and abs(f['err']) > .45
                                                      for f in cf),
                            neighbour_lane_accepted=sum(f['result'] in ('accepted', 'reacquired') and f['err'] is not None
                                                        and abs(f['err']) > .45 for f in cf),
                            median_abs_err_valid_m=errs[len(errs) // 2] if errs else None,
                            p90_abs_err_valid_m=errs[int(.9 * len(errs))] if errs else None)
    est_err = [abs(r['lane_y'] - r['truth']['y']) for r in rows if r['lane_y'] is not None]
    coasting = sum(r['reason'] == 'lane centre (coasting)' for r in moving)
    return dict(
        states=list(states), t_start=t_start, t_end=rows[-1]['t'], duration_s=rows[-1]['t'] - t_start,
        y_max_m=max(abs(y) for y in ys), y_rms_m=math.sqrt(sum(y * y for y in ys) / len(ys)),
        y_mean_m=sum(ys) / len(ys),
        y_max_settled_m=max((abs(r['truth']['y']) for r in settled), default=None),
        yaw_weave_half_p2p_deg=amp, yaw_weave_period_s=period, yaw_zero_crossings=crossings,
        heading_rms_deg=(math.sqrt(sum((h - sum(hd) / len(hd)) ** 2 for h in hd) / len(hd)) if hd else None),
        swept_edge_max_m=max(r['truth']['swept_edge'] for r in rows),
        wheel_line_crossings=entries([r['truth']['swept_edge'] > HALF_LANE for r in rows]),
        centre_line_crossings=entries([abs(r['truth']['y']) > HALF_LANE for r in rows]),
        steer_at_cap_ticks=sum(r['at_cap'] for r in moving), moving_ticks=len(moving),
        coasting_ticks=coasting, filter_error_max_m=max(est_err, default=None),
        filter_error_rms_m=(math.sqrt(sum(e * e for e in est_err) / len(est_err)) if est_err else None),
        cameras=per_cam)


def run_case(sim, scene, fraction, case, args):
    offset, yaw_deg = CASES[case]
    sim.loadScene(windows_path(scene))
    body, base, sensors = [sim.getObject(n) for n in ('/AGV', '/AGV/base_link', '/AGV/LyricalSensors')]
    cfg = sim.unpackTable(sim.readCustomDataBlock(body, 'LYRICAL_CONFIG'))
    geometry, course, cameras = cfg['geometry'], cfg['race'], cfg['cameraModels']
    gain = cfg['simulationOnly'].get('driftCurvatureGain', 1.)
    k_pull = 2 * math.tan(math.radians(args.pull_deg)) / geometry['wheelbase_m']     # 4WS virtual axle -> curvature
    drift = math.degrees(k_pull * 5.) / gain
    cfg['plant'] = profile(geometry, 'pavement', drift_deg_per_5m=drift)
    sim.writeCustomDataBlock(body, 'LYRICAL_CONFIG', sim.packTable(cfg))
    base_to_body = sim.getObjectMatrix(body, base)
    course_pose = sim.buildMatrix(course_point(course, course['start_base_s'], offset),
                                  [0., -math.radians(course['grade_deg']), 0.])
    misaim = sim.buildMatrix([0., 0., 0.], [0., 0., math.radians(yaw_deg)])
    sim.setObjectMatrix(body, -1, sim.multiplyMatrices(sim.multiplyMatrices(course_pose, misaim), base_to_body))
    sim.writeCustomDataBlock(body, 'SENSOR_OPTIONS', sim.packTable(
        dict(images=args.lane_source == 'rendered', visualize=False, bridgeStreaming=True,
             raceLaneTruth=args.lane_source == 'truth', cameraHz=args.camera_hz)))
    rng = random.Random(f'{args.seed}-{fraction}-{case}')
    detector = {n: LaneDetector(CameraModel.from_config(ROOT / 'johnny/config', n), tile_seams=args.tile_seams)
                for n in ('front', 'rear')}
    core = LaneRace(geometry, cameras, course['length_m'], start_edge_gap_m=START_GAP_M, speed_fraction=fraction,
                    target_overshoot_m=.4, tape_width_m=course['tape_width_m'], race_timeout_s=args.race_timeout_s,
                    use_confirmed_tape=False, finish_odom_extension_m=.10, filter_rear_lane_jumps=True)
    setup = json.loads((ROOT / 'johnny/config/drive_setup.json').read_text(encoding='utf-8'))
    model = DriveModel(geometry, setup)
    odom = WheelOdometry(geometry['encoder_counts_per_meter'], setup['encoder_forward_sign'])
    cad = json.loads((ROOT / 'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
    bounds = render((ROOT / 'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text(), geometry, cad)
    footprint = json.loads(bounds['local_costmap']['local_costmap']['ros__parameters']['footprint'])
    pivot = cfg['simulationOnly']['steerPivotY']
    bottom_edge = -course['tape_width_m'] / 2
    top_edge = course['length_m'] + course['tape_width_m'] / 2
    command_period = 1 / geometry['command_rate_hz']
    cap_wz_per_v = 2 * math.tan(math.radians(6.)) / geometry['wheelbase_m']

    speed_q, steer_q, camera_q = deque(), deque(), deque()
    applied_speed = applied_delta = delta_cmd = throttle = 0.
    imu_yaw = truth = initial_truth = turn_truth = None
    wheel_steer = 0.
    started = done_at = first_finish = None
    next_tick, sim_time, progress_at = 0., 0., 10.
    ticks, frames, transitions, relocks = [], [], [], []
    image_stats = {n: Counter() for n in ('front', 'rear')}
    last_s, last_progress_t = None, 0.
    reason = 'time budget'
    wall_start = time.monotonic()
    batch = dict(collision_steps=0)
    sim.setStepping(True)
    sim.startSimulation()
    try:
        while sim_time < args.race_timeout_s + 5.:
            sim.step()
            batch = sim.callScriptFunction('bridgeExchange', sensors)
            sim_time = batch['time']
            if batch['dropped']:
                raise RuntimeError('native sensor queue overflow')
            for frame in batch['frames']:
                state = frame.get('state')
                if state:
                    e1 = round(state['frontEncoderCounts']) % 65536
                    e2 = round(state['rearEncoderCounts']) % 65536
                    if odom.update(state['time'], e1, e2, applied_delta, model):
                        core.wheel_input(state['time'], odom.v, odom.wz, sim_time)
                    pos = state.get('jointPositions') or []
                    if len(pos) >= 4:      # front_left_steer, ..., front_right_steer at 0 and 2
                        wheel_steer = (pos[0] + pos[2]) / 2
                imu = frame.get('imu')
                if imu:
                    imu_yaw = quat_yaw(imu['quaternion'])
                    core.imu_input(imu['time'], sim_time, imu_yaw)
                if 'truth' in frame:
                    truth = truth_row(frame['truth'], course, geometry, pivot, footprint)
                    if started is not None and turn_truth and first_finish is None \
                            and truth['s'] - truth['reach'] <= bottom_edge:
                        first_finish = truth['t'] - started
                for name, data in frame.get('images', {}).items():
                    image_stats[name]['rendered'] += 1
                    camera_q.append((frame['time'] + args.camera_latency_s, name, frame['time'], data['jpeg']))
                if args.lane_source == 'truth' and frame.get('race_truth'):
                    # Geometric lane truth (same contract as the detector) + 2D-sim-like noise / dropout / jumps.
                    for lane in lane_from_truth(course, cameras, frame['race_truth'], frame['time']):
                        name = lane['camera']
                        image_stats[name]['rendered'] += 1
                        if rng.random() < args.truth_dropout:
                            image_stats[name]['dropped'] += 1
                            continue
                        lane['lateral_offset_m'] += rng.gauss(0., args.truth_noise_m)
                        if rng.random() < args.truth_jump_p:
                            lane['lateral_offset_m'] += rng.choice((-.6, .6))
                        lane['heading_err_rad'] += rng.gauss(0., math.radians(args.truth_noise_deg))
                        camera_q.append((frame['time'] + args.camera_latency_s, name, frame['time'], lane))
            while camera_q and camera_q[0][0] <= sim_time + 1e-6:
                _, name, stamp, payload = camera_q.popleft()
                if isinstance(payload, dict):
                    lane = payload
                else:
                    lane = dict(camera=name, stamp=stamp, **rendered_lane(payload, cameras[name], detector[name]))
                image_stats[name]['processed'] += 1
                f = core.filter
                before = (f.accepted, f.rejected, f.reacquired)
                valid = core.lane_input(lane, sim_time, sim_time)
                after = (f.accepted, f.rejected, f.reacquired)
                result = ('accepted' if after[0] > before[0] else 'reacquired' if after[2] > before[2]
                          else 'rejected' if after[1] > before[1] else None)   # a re-lock also counts a rejection
                if valid:
                    image_stats[name]['valid'] += 1
                if result:
                    image_stats[name][result] += 1
                err = None
                if valid and truth is not None and imu_yaw is not None:
                    y_cam, psi_m = to_lane_frame(name, lane['lateral_offset_m'], lane['heading_err_rad'])
                    err = y_cam - cameras[name]['xyz'][0] * math.sin(psi_m) - truth['y']
                frames.append(dict(t=sim_time, camera=name, valid=valid, result=result, err=err,
                                   conf=lane['confidence'], state=core.state))
                if result == 'reacquired':
                    relocks.append(dict(t=sim_time, camera=name, filter_y=f.y,
                                        truth_y=truth['y'] if truth else None))
            if started is None and sim_time >= .6:
                ok, message = core.start(sim_time, sim_time)
                if not ok:
                    raise RuntimeError(message)
                started, initial_truth = sim_time, truth
                filter_start = dict(y=core.filter.y, psi_deg=math.degrees(core.filter.psi(imu_yaw)))
            if sim_time >= next_tick - 1e-6:
                next_tick += command_period
                command = core.tick(sim_time, sim_time)
                if not transitions or command.state != transitions[-1]['state']:
                    transitions.append(dict(t=sim_time, state=command.state, reason=command.reason, truth=truth))
                    if command.state == 'RETURN':
                        turn_truth = truth
                delta_cmd = model.delta_for(command.vx, command.wz, delta_cmd)     # BaseNode.drive, hold OFF
                delta_cmd = max(-model.lock, min(model.lock, delta_cmd))
                throttle = model.ramp(throttle, model.throttle_for(command.vx), command_period)
                speed_q.append((sim_time + SPEED_DELAY_S, model.speed_for(throttle)))
                steer_q.append((sim_time + args.steer_delay_s, delta_cmd))
                if started is not None:
                    f = core.filter
                    ticks.append(dict(
                        t=sim_time, state=command.state, reason=command.reason, vx=command.vx, wz=command.wz,
                        delta_cmd=delta_cmd, delta_applied=applied_delta, wheel_steer=wheel_steer,
                        at_cap=abs(command.vx) > .05 and abs(command.wz) >= .999 * abs(command.vx) * cap_wz_per_v,
                        lane_y=f.y if f.started else None, lane_psi=f.psi(imu_yaw) if f.started else None,
                        sigma_y=f.sigma_y if f.started else None, integral=core.steer.integral,
                        odom_s=core.position(sim_time), truth=truth))
                if command.state == 'FAULT':
                    reason = 'FAULT: ' + command.reason
                    break
                if command.state == 'DONE':
                    if done_at is None:
                        done_at = sim_time
                    if sim_time - done_at >= .4 and truth and truth['speed'] < .005:
                        reason = 'settled'
                        break
            sent = False
            while speed_q and speed_q[0][0] <= sim_time + 1e-6:
                applied_speed = speed_q.popleft()[1]
                sent = True
            while steer_q and steer_q[0][0] <= sim_time + 1e-6:
                applied_delta = steer_q.popleft()[1]
                sent = True
            if sent:
                sim.callScriptFunction('bridgeExchange', sensors, dict(
                    time=sim_time, vx=applied_speed, vy=0., wz=model.yaw_rate(applied_speed, applied_delta),
                    steer_mode='4ws'))
            if truth is not None and started is not None:
                if abs(truth['y']) > 2.2 or not course['minimum_s'] <= truth['s'] <= course['maximum_s'] \
                        or abs(truth['height']) > .3:
                    reason = 'left the road'
                    break
                if last_s is None or abs(truth['s'] - last_s) > .01:
                    last_s, last_progress_t = truth['s'], sim_time
                elif sim_time - last_progress_t > 15. and core.state != 'DONE':
                    reason = 'no progress for 15 s'
                    break
            elapsed = sim_time - started if started is not None else -1.
            if elapsed >= progress_at:
                y = truth['y'] if truth else float('nan')
                s = truth['s'] if truth else float('nan')
                print(f'  {fraction:.0%} {case} {elapsed:.0f} s {core.state} odom {core.position(sim_time):.2f} m '
                      f'truth s {s:.2f} y {y:+.3f} filter y {core.filter.y:+.3f} '
                      f'acc/rej {core.filter.accepted}/{core.filter.rejected} wall {time.monotonic() - wall_start:.0f} s',
                      flush=True)
                progress_at += 10.
    finally:
        sim.stopSimulation()
        sim.setStepping(False)
        while sim.getSimulationState() != sim.simulation_stopped:
            time.sleep(.01)

    try:
        legs = dict(uphill=leg_metrics(ticks, frames, ('UPHILL', 'TURN'), args.skip_s),
                    downhill=leg_metrics(ticks, frames, ('RETURN', 'FINISH', 'DONE'), args.skip_s))
        moving = [r for r in ticks if r['state'] in ('UPHILL', 'RETURN') and r['truth'] is not None]
        tt = [r['t'] for r in moving]
        steer_lag = lag_s(tt, [r['delta_cmd'] for r in moving], [r['wheel_steer'] for r in moving])
        # Axle angle <-> curvature k = wz / v_signed (truth speed is unsigned).
        yaw_lag = lag_s(tt, [r['delta_cmd'] for r in moving],
                        [r['truth']['wz'] / max(r['truth']['speed'], .2) * (1 if r['vx'] >= 0 else -1)
                         for r in moving]) if moving else None
    except Exception as exc:       # keep the run: metrics can be recomputed from the trace
        legs, steer_lag, yaw_lag = dict(error=repr(exc)), None, None
    turn_overrun = turn_truth['s'] + turn_truth['reach'] - top_edge if turn_truth else None
    finish_overrun = bottom_edge - (truth['s'] - truth['reach']) if reason == 'settled' and truth else None
    f = core.filter
    summary = dict(
        speed_fraction=fraction, case=case, staging=dict(offset_m=offset, yaw_deg=yaw_deg),
        termination=reason, final_state=core.state, done=core.state == 'DONE' and reason == 'settled',
        finish_time_s=first_finish, controller_finish_s=core.finish_s,
        turnaround_far_edge_overrun_m=turn_overrun, finish_far_edge_overrun_m=finish_overrun,
        final_truth=truth, end_odometry_s_m=core.position(sim_time), initial_truth=initial_truth,
        filter_start=filter_start if started is not None else None,
        lane_filter=dict(accepted=f.accepted, rejected=f.rejected, reacquired=f.reacquired,
                         unwrapped=getattr(f, 'unwrapped', 0)),
        relocks=relocks, image_stats={k: dict(v) for k, v in image_stats.items()},
        legs=legs, measured_lag_s=dict(cmd_to_wheel_angle=steer_lag, cmd_to_truth_curvature=yaw_lag),
        collision_steps=batch['collision_steps'], transitions=transitions,
        wall_s=time.monotonic() - wall_start, sim_s=sim_time)
    trace = dict(ticks=[dict(t=round(r['t'], 3), st=r['state'][0], y=round(r['truth']['y'], 4) if r['truth'] else None,
                             hd=round(r['truth']['heading_deg'], 2) if r['truth'] else None,
                             s=round(r['truth']['s'], 3) if r['truth'] else None,
                             ly=None if r['lane_y'] is None else round(r['lane_y'], 4),
                             lp=None if r['lane_psi'] is None else round(math.degrees(r['lane_psi']), 2),
                             sg=None if r['sigma_y'] is None else round(r['sigma_y'], 3),
                             wz=round(r['wz'], 4), dc=round(math.degrees(r['delta_cmd']), 2),
                             ws=round(math.degrees(r['wheel_steer']), 2), co=r['reason'].endswith('(coasting)'))
                        for r in ticks],
                 frames=[dict(t=round(x['t'], 3), c=x['camera'][0], v=int(x['valid']), r={'reacquired': 'R'}.get(x['result'], (x['result'] or '-')[0]),
                              e=None if x['err'] is None else round(x['err'], 3), q=round(x['conf'], 2))
                         for x in frames])
    return summary, trace


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--sim-host', default='192.168.86.53')
    parser.add_argument('--port', type=int, default=23010)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True, help='summary JSON; traces go to <stem>_traces/')
    parser.add_argument('--speeds', type=float, nargs='+', default=[.5, 1.])
    parser.add_argument('--cases', nargs='+', default=['c0', 'c1', 'c2'], choices=sorted(CASES))
    parser.add_argument('--steer-delay-s', type=float, default=.40,
                        help='steering command transport delay; plus ~0.05 s plant hold/slew/sampling = ~0.45 s loop')
    parser.add_argument('--pull-deg', type=float, default=.5, help='steering pull, deg of virtual 4WS axle (+ = left)')
    parser.add_argument('--camera-hz', type=float, default=20., help='Pi cameras deliver ~19.4 Hz (Dec 3 recheck)')
    parser.add_argument('--camera-latency-s', type=float, default=0.)
    parser.add_argument('--race-timeout-s', type=float, default=120.)
    parser.add_argument('--skip-s', type=float, default=2., help='leg start excluded from the weave / settled max')
    parser.add_argument('--lane-source', choices=('rendered', 'truth'), default='rendered',
                        help='truth = geometric lane truth + noise (isolates the control loop from the detector)')
    parser.add_argument('--truth-noise-m', type=float, default=.03)
    parser.add_argument('--truth-noise-deg', type=float, default=1.)
    parser.add_argument('--truth-dropout', type=float, default=.1)
    parser.add_argument('--truth-jump-p', type=float, default=.05, help='+-0.6 m lens-offset jumps (2D sim default)')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--lookahead-per-mps', type=float, default=None,
                        help='override lane_filter.LOOKAHEAD_PER_MPS (steering lead point L = this * |v|)')
    parser.add_argument('--no-tile-seams', dest='tile_seams', action='store_false',
                        help='painted-line detector mode (the 28.84 m scene has black lines; the real car uses seams)')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    sim = RemoteAPIClient(host=args.sim_host, port=args.port).require('sim')
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError('simulator must be stopped')
    if args.lookahead_per_mps is not None:
        lane_filter_module.LOOKAHEAD_PER_MPS = args.lookahead_per_mps
    scene = args.scene.resolve()
    sources = [ROOT / 'ros2_ws/src/robot_navigation/robot_navigation' / n
               for n in ('lane_filter.py', 'lane_race.py', 'heading_race.py', 'race.py')]
    sources += [ROOT / 'ros2_ws/src/robot_perception/robot_perception/lane.py', Path(__file__)]
    report = dict(scene=scene.name, scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest(),
                  source_sha256={str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()[:16]
                                 for p in sources},
                  settings=dict(lookahead_per_mps=lane_filter_module.LOOKAHEAD_PER_MPS, steer_delay_s=args.steer_delay_s, speed_delay_s=SPEED_DELAY_S, pull_deg=args.pull_deg,
                                camera_hz=args.camera_hz, camera_latency_s=args.camera_latency_s,
                                lane_source=args.lane_source,
                                truth_noise=dict(m=args.truth_noise_m, deg=args.truth_noise_deg,
                                                 dropout=args.truth_dropout, jump_p=args.truth_jump_p, seed=args.seed),
                                detector=f'LaneDetector tile_seams={args.tile_seams}, production calibration, '
                                         'rendered JPEG q90',
                                race='LaneRace (lane_filter:=true), target_overshoot 0.4, finish_odom_extension 0.10, '
                                     'filter_rear_lane_jumps true, use_confirmed_tape false, base heading hold OFF',
                                cases={k: CASES[k] for k in args.cases}),
                  scope='native stepped CoppeliaSim; no ROS transport/base_node; ideal IMU; flat-calibrated drivetrain',
                  runs=[])
    traces = args.output.with_name(args.output.stem + '_traces')
    traces.mkdir(parents=True, exist_ok=True)
    for fraction in args.speeds:
        for case in args.cases:
            print(f'run {fraction:.0%} {case} {scene.name} steer delay {args.steer_delay_s} s', flush=True)
            summary, trace = run_case(sim, scene, fraction, case, args)
            report['runs'].append(summary)
            args.output.write_text(json.dumps(report, indent=1) + '\n', encoding='utf-8')
            (traces / f'{int(fraction * 100)}_{case}.json').write_text(json.dumps(trace), encoding='utf-8')
            up, down = summary['legs']['uphill'], summary['legs']['downhill']
            print(json.dumps(dict(speed=fraction, case=case, termination=summary['termination'],
                                  done=summary['done'], finish_s=summary['finish_time_s'],
                                  up_ymax=up and round(up['y_max_m'], 3), down_ymax=down and round(down['y_max_m'], 3),
                                  up_weave=up and up['yaw_weave_half_p2p_deg'],
                                  down_weave=down and down['yaw_weave_half_p2p_deg'],
                                  filter=summary['lane_filter'], lag=summary['measured_lag_s'],
                                  wall=round(summary['wall_s']))), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
