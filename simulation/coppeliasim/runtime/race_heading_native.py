"""Native CoppeliaSim race using the hybrid controller and rendered images."""

import argparse
from collections import Counter, deque
import hashlib
import io
import json
import math
from pathlib import Path
import sys
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[3]
for package in ('robot_navigation', 'robot_description', 'robot_hardware', 'robot_perception'):
    sys.path.insert(0, str(ROOT / 'ros2_ws/src' / package))

from robot_description.camera_geometry import calibrate_simulator_image
from robot_hardware.drive_model import DriveModel
from robot_hardware.heading_hold import HeadingHold
from robot_hardware.odometry import WheelOdometry
from robot_navigation.calibration import profile
from robot_navigation.heading_race import HeadingRace
from robot_navigation.parameters import render
from robot_navigation.race_geometry import course_point, course_position, tire_reach_lower_bound
from robot_perception.lane import CameraModel, LaneDetector, cv2

COMMAND_DELAY_S = .06
DROPOUT_S = 1.
MISAIM_DEG = 1.
START_GAP_M = .02


def read_json(path):
    return json.loads((ROOT / path).read_text(encoding='utf-8'))


def yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def rendered_lane(jpeg, name, stamp, model, detector):
    with Image.open(io.BytesIO(jpeg)) as native:
        calibrated = calibrate_simulator_image(native.convert('RGB'), model)
        # Match the production bridge's bottom-up RGB to upright BGR.
        image = np.ascontiguousarray(np.asarray(calibrated)[::-1, :, ::-1])
    return dict(camera=name, stamp=stamp, **detector.detect(image))


def truth_row(truth, course, geometry, pivot, footprint):
    pose = truth['pose']
    x, y, z, w = pose[3:]
    axes = ((1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)),
            (2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x)),
            (2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)))
    dots = [sum(a*b for a, b in zip(axis, course['tangent'])) for axis in axes]
    reach = tire_reach_lower_bound(geometry, pivot, *dots)
    support = max(abs(px*axes[0][1] + py*axes[1][1]) for px, py in footprint)
    height = sum((p - o) * n for p, o, n in zip(pose[:3], course['origin'], course['normal']))
    return dict(t=truth['time'], s=course_position(course, pose[:3]), y=pose[1], height=height,
                reach=reach, swept_edge=abs(pose[1]) + support,
                heading_deg=math.degrees(math.atan2(axes[0][1], dots[0])),
                speed=math.hypot(*truth['worldVelocity']))


def audit_finish(run):
    """A simulator body beyond the road can report zero speed when suspended."""
    course = run['course']
    end = run['final_truth']
    lower, upper = course['minimum_s'], course['maximum_s']
    # Former recordings may omit normal height, but still give the along-road
    # projection and lateral coordinate. Preserve an explicit height unknown.
    within_length = lower <= end['s'] <= upper
    within_width = abs(end['y']) < course['lanes'] * course['lane_width_m'] / 2
    height_ok = abs(end['height']) < .15 if 'height' in end else None
    stopped_on_ramp = within_length and within_width and height_ok is not False and end['speed'] < .005
    run['checks']['finished_on_ramp'] = stopped_on_ramp
    run['finish_surface_audit'] = dict(within_length=within_length, within_width=within_width,
                                        normal_height_ok=height_ok)
    if not stopped_on_ramp:
        run.setdefault('terminal_projected_overrun_m', run['finish_far_edge_overrun_m'])
        run['finish_far_edge_overrun_m'] = None
        run['checks']['finished'] = False
        run['checks']['finish_overrun_nonnegative'] = False
        if run['termination'] == 'settled':
            run['termination'] = 'simulator body stopped beyond the ramp'
    run['success'] = all(run['checks'].values())
    return run


def run(sim, scene, fraction):
    sim.loadScene(str(scene))
    body, base, sensors = [sim.getObject(name) for name in
                           ('/AGV', '/AGV/base_link', '/AGV/LyricalSensors')]
    cfg = sim.unpackTable(sim.readCustomDataBlock(body, 'LYRICAL_CONFIG'))
    geometry, course, cameras = cfg['geometry'], cfg['race'], cfg['cameraModels']
    if (course['length_m'], course['grade_deg']) != (28.96, 6.):
        raise ValueError('Expected the 28.96 m / 6 degree course')
    cfg['plant'] = profile(geometry, 'pavement', drift_deg_per_5m=19.)
    sim.writeCustomDataBlock(body, 'LYRICAL_CONFIG', sim.packTable(cfg))
    base_to_body = sim.getObjectMatrix(body, base)
    course_pose = sim.buildMatrix(course_point(course, course['start_base_s'], 0.),
                                  [0., -math.radians(course['grade_deg']), 0.])
    misaim = sim.buildMatrix([0., 0., 0.], [0., 0., math.radians(MISAIM_DEG)])
    staged_pose = sim.multiplyMatrices(sim.multiplyMatrices(course_pose, misaim), base_to_body)
    sim.setObjectMatrix(body, -1, staged_pose)
    options = dict(images=True, visualize=False, bridgeStreaming=True, raceLaneTruth=False, cameraHz=30.)
    sim.writeCustomDataBlock(body, 'SENSOR_OPTIONS', sim.packTable(options))
    detector = {name: LaneDetector(CameraModel.from_config(ROOT / 'johnny/config', name),
                                   tile_seams=True) for name in ('front', 'rear')}
    core = HeadingRace(geometry, cameras, course['length_m'], start_edge_gap_m=START_GAP_M,
                       speed_fraction=fraction, target_overshoot_m=.4,
                       tape_width_m=course['tape_width_m'], use_confirmed_tape=False)
    setup = read_json('johnny/config/drive_setup.json')
    model = DriveModel(geometry, setup)
    odom = WheelOdometry(geometry['encoder_counts_per_meter'], setup['encoder_forward_sign'])
    hold = HeadingHold(keep_target_on_stop=True)
    cad = read_json('ros2_ws/src/robot_description/meshes/cad_manifest.json')
    nav_config = (ROOT / 'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text()
    bounds = render(nav_config, geometry, cad)
    footprint = json.loads(bounds['local_costmap']['local_costmap']['ros__parameters']['footprint'])
    pivot = cfg['simulationOnly']['steerPivotY']
    top_edge = course['length_m'] + course['tape_width_m']/2
    bottom_edge = -course['tape_width_m']/2
    # Halfway down in the ideal constant-speed run. Use elapsed time, never
    # scoring truth, to trigger the one-second camera outage.
    dropout_start = 1.5 * course['length_m'] / core.maximum
    dropout_end = dropout_start + DROPOUT_S
    dropout_checks = []
    dropout_states = set()
    image_stats = {name: Counter() for name in cameras}
    steering_source = Counter()
    queue = deque()
    actual_yaw = truth = initial_truth = turn_truth = None
    max_y = max_sweep = throttle = delta = 0.
    first_finish = started = done_at = command = None
    transitions = []
    progress_at = 10.
    command_period = 1 / geometry['command_rate_hz']
    next_tick = 0.
    sim_time = 0.
    wall_start = time.monotonic()
    reason = 'time budget'
    sim.setStepping(True)
    sim.startSimulation()
    try:
        while sim_time < core.timeout_s + 3.:
            sim.step()
            batch = sim.callScriptFunction('bridgeExchange', sensors)
            sim_time = batch['time']
            if batch['dropped']:
                raise RuntimeError('Native sensor queue overflow')
            elapsed = sim_time - started if started is not None else -1.
            for frame in batch['frames']:
                if 'race_truth' in frame:
                    raise RuntimeError('Oracle lane input is enabled')
                state = frame.get('state')
                if state:
                    # Match firmware-style encoder wrapping and the production
                    # slip rejection, using the base's last steering command.
                    e1 = round(state['frontEncoderCounts']) % 65536
                    e2 = round(state['rearEncoderCounts']) % 65536
                    stamp = state['time']
                    if odom.update(stamp, e1, e2, delta, model):
                        core.wheel_input(stamp, odom.v, odom.wz, sim_time)
                imu = frame.get('imu')
                if imu:
                    actual_yaw = yaw(imu['quaternion'])
                    core.imu_input(imu['time'], sim_time)
                for name, data in frame.get('images', {}).items():
                    counts = image_stats[name]
                    counts['rendered'] += 1
                    if dropout_start <= elapsed < dropout_end:
                        counts['intentionally_dropped'] += 1
                        continue
                    lane = rendered_lane(data['jpeg'], name, frame['time'], cameras[name], detector[name])
                    counts['processed'] += 1
                    if core.lane_input(lane, sim_time, sim_time):
                        counts['accepted_lane'] += 1
                        if lane['tape_distance_m'] is not None:
                            counts['tape_observations'] += 1
                if 'truth' in frame:
                    truth = truth_row(frame['truth'], course, geometry, pivot, footprint)
                    if started is not None:
                        max_y = max(max_y, abs(truth['y']))
                        max_sweep = max(max_sweep, truth['swept_edge'])
                        if turn_truth and first_finish is None and truth['s'] - truth['reach'] <= bottom_edge:
                            first_finish = truth['t'] - started
            if started is None and sim_time >= .6:
                ok, message = core.start(sim_time, sim_time)
                if not ok:
                    raise RuntimeError(message)
                started, initial_truth = sim_time, truth
            if sim_time >= next_tick - 1e-6:
                next_tick += command_period
                command = core.tick(sim_time, sim_time)
                if not transitions or command.state != transitions[-1]['state']:
                    transitions.append(dict(t=sim_time, state=command.state, reason=command.reason, truth=truth))
                    if command.state == 'RETURN':
                        turn_truth = truth
                if command.vx:
                    steering_source[command.reason] += 1
                if dropout_start + core.lease_s + command_period <= elapsed < dropout_end:
                    dropout_states.add(command.state)
                    dropout_checks.append(abs(command.vx) == core.maximum and command.wz == 0.)
                # Same additive steering computation as BaseNode.drive. Use its
                # throttle map/ramp and let the Lua drivetrain model the dynamics.
                delta = model.delta_for(command.vx, command.wz, delta)
                delta += hold.correction(command.vx, 0., actual_yaw, command_period, model)
                delta = max(-model.lock, min(model.lock, delta))
                throttle = model.ramp(throttle, model.throttle_for(command.vx), command_period)
                speed = model.speed_for(throttle)
                queue.append((sim_time + COMMAND_DELAY_S, speed, model.yaw_rate(speed, delta)))
                if command.state == 'FAULT':
                    reason = command.reason
                    break
                if command.state == 'DONE':
                    if done_at is None:
                        done_at = sim_time
                    if sim_time - done_at >= .4 and truth and truth['speed'] < .005:
                        reason = 'settled'
                        break
            ready = None
            while queue and queue[0][0] <= sim_time + 1e-6:
                ready = queue.popleft()
            if ready:
                _, speed, turn = ready
                sim.callScriptFunction('bridgeExchange', sensors,
                                       dict(time=sim_time, vx=speed, vy=0., wz=turn, steer_mode='4ws'))
            if elapsed >= progress_at:
                print(f'{fraction:.0%}, {elapsed:.0f} sim s, {core.state}, odom {core.position(sim_time):.2f} m',
                      flush=True)
                progress_at += 10.
    finally:
        sim.stopSimulation()
        sim.setStepping(False)
        while sim.getSimulationState() != sim.simulation_stopped:
            time.sleep(.01)
    turn_overrun = turn_truth['s'] + turn_truth['reach'] - top_edge if turn_truth else None
    finish_overrun = bottom_edge - (truth['s'] - truth['reach']) if reason == 'settled' else None
    checks = dict(
        finished=first_finish is not None and reason == 'settled',
        lane_contained=max_sweep < course['lane_width_m']/2,
        zero_contacts=batch['collision_steps'] == 0,
        turn_crossed_and_stopped=turn_overrun is not None and turn_overrun >= 0 and turn_truth['speed'] < .04,
        finish_overrun_nonnegative=finish_overrun is not None and finish_overrun >= 0,
        camera_steering_used=steering_source['heading hold + camera'] > 0,
        dropout_fallback=bool(dropout_checks) and all(dropout_checks),
        one_degree_misaim=initial_truth is not None and abs(initial_truth['heading_deg'] - MISAIM_DEG) < .25)
    return audit_finish(dict(speed_fraction=fraction, checks=checks, course=course,
                initial_truth=initial_truth, turn_truth=turn_truth, final_truth=truth,
                finish_time_s=first_finish, maximum_lane_offset_m=max_y,
                maximum_swept_footprint_edge_m=max_sweep,
                turnaround_far_edge_overrun_m=turn_overrun, finish_far_edge_overrun_m=finish_overrun,
                steering_source_ticks=dict(steering_source), image_stats=image_stats,
                dropout=dict(start_elapsed_s=dropout_start, end_elapsed_s=dropout_end,
                             fallback_ticks=len(dropout_checks), states=sorted(dropout_states)),
                collision_steps=batch['collision_steps'], transitions=transitions, termination=reason,
                accepted_tape_planes=core.planes, rejected_tapes=core.rejected_tapes,
                end_odometry_s_m=core.position(sim_time), wall_s=time.monotonic()-wall_start))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=23010)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--scene', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--speed', type=float, choices=(.5, 1.), action='append')
    inputs.add_argument('--audit-recorded', type=Path, help='Re-score existing native result without running the sim')
    args = parser.parse_args()
    if args.audit_recorded:
        report = json.loads(args.audit_recorded.read_text(encoding='utf-8'))
        report['finish_audit_revision'] = hashlib.sha256(Path(__file__).read_text().encode()).hexdigest()
        for run in report['runs']:
            audit_finish(run)
        report['success'] = all(row['success'] for row in report['runs'])
        args.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
        return 0 if report['success'] else 1
    cv2.setNumThreads(1)
    sim = RemoteAPIClient(port=args.port).require('sim')
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError('Dedicated simulator must be stopped')
    scene = args.scene.resolve()
    report = dict(scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest(),
                  camera_source='CoppeliaSim rendered JPEG, production calibration and tile_seams=True',
                  tape_control=False, ros_transport_tested=False, command_delay_s=COMMAND_DELAY_S,
                  plant_scope='Ideal relative IMU, empirical flat-calibrated Lua drivetrain on a graded road',
                  revision=hashlib.sha256(Path(__file__).read_text().encode()).hexdigest(), runs=[])
    for fraction in args.speed or (.5, 1.):
        result = run(sim, scene, fraction)
        report['runs'].append(result)
        report['success'] = all(row['success'] for row in report['runs'])
        args.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
        print(json.dumps(dict(speed=fraction, success=result['success'],
                              offset=result['maximum_lane_offset_m'], checks=result['checks'])), flush=True)
    return 0 if report['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
