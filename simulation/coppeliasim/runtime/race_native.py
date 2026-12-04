"""Native stepped Event 2 acceptance when a ROS runtime is unavailable.

Runs the production Race core and Lua plant, source sensor schedules, queued
bridgeExchange frames and optional wall pacing. Does NOT test ROS publication,
launch, DDS delivery or the real image detector. Existing ROS reports remain.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROOT = Path(__file__).resolve().parents[3]
for package in ('robot_navigation', 'robot_description'):
    sys.path.insert(0, str(ROOT/'ros2_ws/src'/package))
from robot_navigation.calibration import profile
from robot_navigation.race import Race
from robot_navigation.race_audit import tape_stop
from robot_navigation.race_geometry import course_point, course_position, lane_from_truth, tire_reach_lower_bound
from robot_navigation.parameters import render


def run(sim, scene, case, paced):
    sim.loadScene(str(scene)); body = sim.getObject('/AGV'); base = sim.getObject('/AGV/base_link')
    sensor = sim.getObject('/AGV/LyricalSensors')
    cfg = sim.unpackTable(sim.readCustomDataBlock(body, 'LYRICAL_CONFIG'))
    g, course = cfg['geometry'], cfg['race']
    cfg['plant'] = profile(g, 'pavement', drift_deg_per_5m=case.get('drift', 19.))
    sim.writeCustomDataBlock(body, 'LYRICAL_CONFIG', sim.packTable(cfg))
    relative = sim.getObjectMatrix(body, base)
    ground = sim.buildMatrix(course_point(course, course['start_base_s'], case.get('offset', 0.)),
                             [0., -math.radians(course['grade_deg']), 0.])
    ground = sim.multiplyMatrices(ground, sim.buildMatrix([0.,0.,0.], [0.,0.,math.radians(case.get('yaw', 0.))]))
    sim.setObjectMatrix(body, -1, sim.multiplyMatrices(ground, relative))
    sim.writeCustomDataBlock(body, 'SENSOR_OPTIONS', sim.packTable(
        dict(images=True, visualize=False, bridgeStreaming=True, raceLaneTruth=True, cameraHz=30.)))
    core = Race(g, cfg['cameraModels'], course['length_m'], start_edge_gap_m=.02,
                speed_fraction=case.get('speed', 1.), tape_width_m=course['tape_width_m'],
                tape_distance_bias_m=case.get('bias', 0.), race_timeout_s=case.get('timeout_s', 120.))
    cad = json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
    bounds = render((ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text(), g, cad)
    footprint = json.loads(bounds['local_costmap']['local_costmap']['ros__parameters']['footprint'])
    hx, hy = max(abs(x) for x,y in footprint), max(abs(y) for x,y in footprint)
    stamps = {name:[] for name in ('wheel','imu','scan','front','rear','lane')}
    transitions = []; poses = []; commands = []; modes = set(); dropout_commands = []
    last_truth = None; last_state = None; last_cmd = None; began = None; first_finish = None
    next_tick = 0.; max_sweep = 0.; max_y = 0.; prestart_zero = True; done_at = None
    progress_s = None; progress_time = 0.; termination_reason = 'time budget'
    sim.setStepping(True); sim.startSimulation(); sim.setThreadSwitchTiming(.00001)
    dt = sim.getSimulationTimeStep(); wall = time.monotonic(); step = 0
    try:
        while step*dt < core.timeout_s + 3.:
            if paced:
                delay = wall+(step+1)*dt-time.monotonic()
                if delay > 0: time.sleep(delay)
            sim.step(); step += 1
            batch = sim.callScriptFunction('bridgeExchange', sensor)
            t = batch['time']
            if batch['dropped']: raise RuntimeError('native sensor queue overflow')
            for frame in batch['frames']:
                if frame.get('race_truth'):
                    stamps['lane'].append(frame['time'])
                    for lane in lane_from_truth(course, cfg['cameraModels'], frame['race_truth'], frame['time']):
                        if lane['tape_distance_m'] is not None:
                            lane['tape_distance_m'] = max(0., lane['tape_distance_m']-case.get('bias', 0.))
                        if not (case.get('dropout') and began is not None and 1.4 < t-began < 2.2):
                            core.lane_input(lane, t, t)
                state = frame.get('state')
                if state:
                    stamps['wheel'].append(state['time']); last_state = state
                    core.wheel_input(state['time'], state['wheelVx'], state['wheelWz'], t)
                    if began is not None: modes.add(state['steerMode'])
                for name in ('imu','scan'):
                    if frame.get(name): stamps[name].append(frame[name]['time'])
                for name in ('front','rear'):
                    if frame.get('images'): stamps[name].append(frame['time'])
                if frame.get('truth'):
                    truth = frame['truth']; p = truth['pose']; x,y,z,w = p[3:]
                    axes = [(1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)),
                            (2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)),
                            (2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y))]
                    dots = [sum(axis[i]*course['tangent'][i] for i in range(3)) for axis in axes]
                    reach = tire_reach_lower_bound(g,cfg['simulationOnly']['steerPivotY'],*dots)
                    last_truth = dict(t=truth['time'],s=course_position(course,p[:3]),y=p[1],
                                      reach=reach,speed=math.sqrt(sum(v*v for v in truth['worldVelocity'])))
                    if began is not None:
                        poses.append(last_truth)
                        max_y = max(max_y, abs(p[1]))
                        max_sweep = max(max_sweep, abs(p[1])+hx*abs(axes[0][1])+hy*abs(axes[1][1]))
                        if core.mode == 'rear' and first_finish is None and last_truth['s']-reach <= -course['tape_width_m']/2:
                            first_finish = truth['time']-began
            if began is None and t >= .6:
                ok, reason = core.start(t,t)
                if not ok: raise RuntimeError('explicit start refused: '+reason)
                began = t
            if t >= next_tick-1e-6:
                next_tick += 1/g['command_rate_hz']
                cmd = core.tick(t,t)
                if last_truth:
                    if progress_s is None or abs(last_truth['s']-progress_s) > .01:
                        progress_s, progress_time = last_truth['s'], t
                if began is None: prestart_zero &= cmd.vx == cmd.wz == 0.
                row = dict(t=t,state=cmd.state,mode=cmd.mode,vx=cmd.vx,wz=cmd.wz,reason=cmd.reason)
                if last_truth:
                    commands.append(dict(row, s=last_truth['s'], speed=last_truth['speed']))
                if not transitions or cmd.state != transitions[-1]['state']:
                    transitions.append(dict(state=cmd.state,t=t,truth=last_truth,mode=last_state.get('steerMode') if last_state else None))
                if case.get('dropout') and began is not None and 1.75 < t-began < 2.18:
                    dropout_commands.append(cmd.vx == cmd.wz == 0.)
                sim.callScriptFunction('bridgeExchange', sensor,
                    dict(time=t,vx=cmd.vx,vy=0.,wz=cmd.wz,steer_mode=cmd.mode))
                last_cmd = cmd
                if cmd.state == 'FAULT':
                    termination_reason = cmd.reason; break
                if cmd.state == 'DONE':
                    if done_at is None: done_at = t
                    # Continue releasing throttle to observe physical settling,
                    # rather than call the controller's wheel threshold full rest.
                    if t-done_at >= .3 and last_truth and last_truth['speed'] < .005:
                        termination_reason = 'completed and physically settled'; break
                elif began is not None and t-progress_time > 15.:
                    termination_reason = 'native audit: no 0.01 m course progress for 15 s'; break
        returned = next((r['truth'] for r in transitions if r['state']=='RETURN'),None)
        ended = last_truth
        edge = g['wheelbase_m']/2+g['wheel_radius_m']
        turn_over = None if not returned else returned['s']+edge-course['length_m']-course['tape_width_m']/2
        finish_over = None if not ended else edge-ended['s']-course['tape_width_m']/2
        rates = {name:(len(values)-1)/(values[-1]-values[0]) for name,values in stamps.items() if len(values)>1}
        checks = dict(done=last_cmd.state=='DONE',prestart_zero=prestart_zero,
            physical_final_rest=bool(done_at is not None and ended and ended['speed'] < .005),
            zero_contacts=batch['collision_steps']==0,all_wheels_inside=max_sweep<course['lane_width_m']/2,
            turn_far_edge=bool(returned and returned['s']+returned['reach']>=course['length_m']+course['tape_width_m']/2),
            finish_far_edge=bool(ended and ended['s']-ended['reach']<=-course['tape_width_m']/2),
            stopped_before_reverse=bool(returned and returned['speed']<.04),
            turnaround_target=turn_over is not None and .17<=turn_over<=.45,
            finish_target=finish_over is not None and .17<=finish_over<=.45,
            steering_modes={'front','rear'}<=modes,
            scheduled_rates=all(abs(rates.get(k,0)-v)<.8 for k,v in dict(wheel=25,imu=25,scan=10,front=30,rear=30,lane=30).items()))
        if case.get('dropout'): checks['lane_loss_zero_straight']=bool(dropout_commands) and all(dropout_commands)
        return dict(case=case,success=all(checks.values()),checks=checks,finish_time_s=first_finish,
                    termination_reason=termination_reason, last_controller_reason=last_cmd.reason,
                    controller_estimated_s_m=core.position(t), final_truth_s_m=ended['s'],
                    rejected_tape_readings=core.rejected_tapes, accepted_tape_planes=core.planes,
                    maximum_uphill_tire_far_edge_overshoot_m=max((r['s']+r['reach']-course['length_m']-course['tape_width_m']/2 for r in poses),default=None),
                    course=course, race_timeout_s=core.timeout_s,
                    tape_stop_audit=dict(uphill=tape_stop(commands,'TURN',course['length_m']+course['tape_width_m']/2,edge,1),
                                         downhill=tape_stop(commands,'FINISH',-course['tape_width_m']/2,edge,-1)),
                    final_truth_speed_mps=ended['speed'] if ended else None,
                    plant_model=cfg['plant'],
                    model_limits='Empirical flat-surface velocity/coast targets drive a graded rigid-body scene. No measured incline motor-load or minimum-duty/stall law; not a physical hill prediction.',
                    maximum_lane_centre_deviation_m=max_y,maximum_swept_footprint_edge_m=max_sweep,
                    turnaround_far_edge_overshoot_m=turn_over,finish_rest_far_edge_overshoot_m=finish_over,
                    native_rates_hz=rates,collision_steps=batch['collision_steps'],transitions=transitions,
                    real_time_factor=t/(time.monotonic()-wall),wall_paced=paced,
                    independent_check='Full 3D truth axes and source-derived tire reach/footprint; core estimates do not score crossings')
    finally:
        sim.stopSimulation(); sim.setStepping(False)
        while sim.getSimulationState()!=sim.simulation_stopped: time.sleep(.01)


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=23010)
    p.add_argument('--scene',default='simulation/coppeliasim/scenes/AGV_Race_QA.ttt');p.add_argument('--output',required=True)
    p.add_argument('--unpaced',action='store_true');p.add_argument('--case',default='all',help='all or comma-separated case names')
    p.add_argument('--timeout-s',type=float,default=120.);a=p.parse_args()
    if not math.isfinite(a.timeout_s) or a.timeout_s <= 0: p.error('--timeout-s must be finite and positive')
    output=Path(a.output);output.parent.mkdir(parents=True,exist_ok=True)
    sim=RemoteAPIClient(port=a.port).require('sim')
    if sim.getSimulationState()!=sim.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    cases=[dict(name='quarter',speed=.25),dict(name='half',speed=.5),dict(name='three_quarter',speed=.75),
           dict(name='full_centre'),dict(name='full_left',offset=.25,yaw=8.,drift=31.),
           dict(name='full_right',offset=-.25,yaw=-8.,drift=-31.),dict(name='lane_dropout',dropout=True),
           dict(name='early_tape_bias',bias=.05)]
    selected=set(a.case.split(','))
    if selected != {'all'} and selected-{c['name'] for c in cases}: raise ValueError('Unknown case')
    cases=[dict(c,timeout_s=a.timeout_s) for c in cases if selected == {'all'} or c['name'] in selected]
    source_paths=['ros2_ws/src/robot_navigation/robot_navigation/'+n+'.py' for n in ('race','race_geometry','race_audit')]
    source_paths += ['simulation/coppeliasim/lua/base.lua','simulation/coppeliasim/lua/sensors.lua',str(Path(__file__).relative_to(ROOT))]
    report=dict(success=False,ros_transport_tested=False,real_image_detector_tested=False,
        source_sha256={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in source_paths},
        scene_sha256=hashlib.sha256((ROOT/a.scene).read_bytes()).hexdigest(),runs=[])
    try:
        for case in cases:
            result=run(sim,(ROOT/a.scene).resolve(),case,not a.unpaced);report['runs'].append(result)
            report['success']=all(r['success'] for r in report['runs'])
            output.write_text(json.dumps(report,indent=2)+'\n')
            print(json.dumps(result),flush=True)
            if not result['success']:break
    finally:sim.loadScene(str(ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'))
    if not report['success']:raise SystemExit(1)


if __name__=='__main__':main()
