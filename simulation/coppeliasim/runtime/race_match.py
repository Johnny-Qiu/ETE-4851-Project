"""Truth-scored Event 2 run on an explicit QA course; no real-car connection."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from acceptance import Monitor, ROOT, windows_path
from robot_navigation.race_geometry import course_position, course_point, tire_reach_lower_bound
from robot_navigation.parameters import render


def main():
    p = argparse.ArgumentParser(); p.add_argument('--sim-host', required=True); p.add_argument('--port', type=int, default=23010)
    p.add_argument('--scene', required=True); p.add_argument('--output', required=True)
    p.add_argument('--drift', type=float, default=19.); p.add_argument('--offset', type=float, default=0.); p.add_argument('--yaw-deg', type=float, default=0.)
    p.add_argument('--drop-lane', action='store_true'); p.add_argument('--speed-fraction', type=float, default=1.)
    a = p.parse_args()
    if os.environ.get('WSL_DISTRO_NAME') != 'AGV-Lyrical' or os.environ.get('ROS_DISTRO') != 'lyrical': raise RuntimeError('Dedicated Lyrical required')
    output = Path(a.output); output.mkdir(parents=True, exist_ok=True)
    s = RemoteAPIClient(host=a.sim_host, port=a.port).require('sim')
    if s.getSimulationState() != s.simulation_stopped: raise RuntimeError('Dedicated simulator must be stopped')
    scene = Path(a.scene).resolve(); s.loadScene(windows_path(scene)); body = s.getObject('/AGV'); base = s.getObject('/AGV/base_link')
    cfg = s.unpackTable(s.readCustomDataBlock(body, 'LYRICAL_CONFIG')); course = cfg['race']; g = cfg['geometry']
    relative = s.getObjectMatrix(body, base)
    grade = math.radians(course['grade_deg']); yaw = math.radians(a.yaw_deg)
    ground = s.buildMatrix(course_point(course, course['start_base_s'], a.offset), [0., -grade, 0.])
    ground = s.multiplyMatrices(ground, s.buildMatrix([0.,0.,0.], [0.,0.,yaw]))
    s.setObjectMatrix(body, -1, s.multiplyMatrices(ground, relative))
    rclpy.init(); monitor = Monitor(); statuses = []; poses = []; transitions = []; last = {}; mode_checks = []
    # Own full 3D truth poses; do not score the controller's integrated estimate.
    def truth(msg):
        p = msg.pose.pose.position; q = msg.pose.pose.orientation
        direction = [1-2*(q.y*q.y+q.z*q.z), 2*(q.x*q.y+q.w*q.z), 2*(q.x*q.z-q.w*q.y)]
        left = [2*(q.x*q.y-q.w*q.z),1-2*(q.x*q.x+q.z*q.z),2*(q.y*q.z+q.w*q.x)]
        up = [2*(q.x*q.z+q.w*q.y),2*(q.y*q.z-q.w*q.x),1-2*(q.x*q.x+q.y*q.y)]
        heading = math.atan2(direction[1], sum(direction[i]*course['tangent'][i] for i in range(3)))
        poses.append(dict(t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9, s=course_position(course,[p.x,p.y,p.z]), y=p.y, yaw=heading,
                          course_axis_dots=[sum(axis[i]*course['tangent'][i] for i in range(3)) for axis in (direction,left,up)],
                          vx=msg.twist.twist.linear.x, wz=msg.twist.twist.angular.z))
    def status(msg):
        nonlocal last
        value = json.loads(msg.data); last = value; value['wall'] = time.monotonic(); statuses.append(value)
        if not transitions or value['state'] != transitions[-1]['state']:
            transitions.append(dict(state=value['state'], elapsed_s=value['elapsed_s'], truth=poses[-1] if poses else None, reason=value['reason']))
            print(json.dumps(transitions[-1]), flush=True)
    monitor.create_subscription(Odometry, '/odometry/filtered', truth, 10)
    monitor.create_subscription(String, '/race/status', status, 10)
    began = None; drop_start = None; drop_end = None
    relay = monitor.create_publisher(String, '/race/lane_control', 10)
    def lane(msg):
        nonlocal drop_start, drop_end
        if a.drop_lane and began is not None and 1.4 < monitor.sim_time-began < 2.2:
            if drop_start is None: drop_start = monitor.sim_time
            drop_end = monitor.sim_time
            return
        relay.publish(msg)
    monitor.create_subscription(String, '/race/lane', lane, 10)
    start = monitor.create_client(Trigger, '/race/start'); children = []; logs = []
    def launch(args, name):
        log = (output/(name+'.log')).open('w'); logs.append(log)
        child = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True); children.append(child)
    result = dict(success=False, course=course, drift_deg_per_5m=a.drift, start_offset_m=a.offset, start_yaw_deg=a.yaw_deg,
        lane_source='same-frame ground_truth; real image detector not used', speed_fraction=a.speed_fraction,
        git_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest(), drop_lane_requested=a.drop_lane)
    result['source_sha256']={str(path.relative_to(ROOT)):hashlib.sha256(path.read_bytes()).hexdigest() for path in [Path(__file__),ROOT/'ros2_ws/src/robot_navigation/robot_navigation/race.py',ROOT/'ros2_ws/src/robot_navigation/robot_navigation/race_node.py']}
    try:
        launch(['ros2','launch','robot_navigation','sim.launch.py',f'geometry_file:={ROOT}/johnny/config/robot_geometry.json',
            f'lidar_mount_file:={ROOT}/johnny/config/lidar_mount.json',f'sim_host:={a.sim_host}',f'sim_port:={a.port}',
            'native_pacer:=true','truth_localization:=true','race_lane_truth:=true','surface:=pavement',f'drift_deg_per_5m:={a.drift}'],'bridge')
        if not monitor.wait(lambda:len(poses)>10,25): raise RuntimeError('No truth poses')
        launch(['ros2','launch','robot_navigation','race.launch.py',f'geometry_file:={ROOT}/johnny/config/robot_geometry.json',
            f'camera_geometry_file:={ROOT}/johnny/config/camera_geometry.json',f'camera_mounts_file:={ROOT}/simulation/coppeliasim/config/camera_mounts.json',
            f'course_length_m:={course["length_m"]}', 'use_sim_time:=true','start_edge_gap_m:=0.02',f'speed_fraction:={a.speed_fraction}',
            f'tape_width_m:={course["tape_width_m"]}', 'tape_distance_bias_m:=0.0',
            'lane_topic:=/race/lane_control'],'runner')
        if not monitor.wait(lambda:last.get('state')=='IDLE' and start.service_is_ready(),15): raise RuntimeError('Race runner not ready')
        monitor.spin(1.)
        result['prestart_zero_commands']=bool(monitor.commands) and all(abs(r['v'])+abs(r['w'])<1e-8 for r in monitor.commands)
        future = start.call_async(Trigger.Request())
        if not monitor.wait(future.done,3) or not future.result().success: raise RuntimeError('Explicit start refused')
        wall = time.monotonic(); began = monitor.sim_time; last_mode = None; mode_wall = wall; mode_recorded = False
        while time.monotonic()-wall < 55:
            monitor.spin(.04)
            if any(child.poll() is not None for child in children): raise RuntimeError('Runtime process exited')
            state = last.get('state')
            if state != last_mode:
                last_mode = state; mode_wall = time.monotonic(); mode_recorded = False
            if not mode_recorded and time.monotonic()-mode_wall > .16:
                native = s.unpackTable(s.readCustomDataBlock(body,'SIM_STATE'))
                mode_checks.append(dict(state=state,mode=native.get('steerMode'),sim_s=monitor.sim_time)); mode_recorded = True
            if state in ('DONE','FAULT') or monitor.collisions: break
        result['real_time_factor'] = (monitor.sim_time-began)/(time.monotonic()-wall)
        monitor.spin(.6)
        active = [row for row in poses if row['t'] >= began]
        endturn = next((row['truth'] for row in transitions if row['state']=='RETURN'),None)
        finish = next((row['truth'] for row in transitions if row['state']=='FINISH'),None)
        # Conservative wheel-plane lower bound: axle projection plus tire radius
        # at worst permitted knuckle angle and CAD-derived spindle sweep. Independent
        # of observed/estimated tape planes. Nominal overshoots also reported.
        cad = json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
        bounds = render((ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text(),g,cad)
        footprint = json.loads(bounds['local_costmap']['local_costmap']['ros__parameters']['footprint'])
        hx = max(abs(x) for x,y in footprint); hy = max(abs(y) for x,y in footprint)
        def extent(row): return hx*abs(math.sin(row['yaw']))+hy*abs(math.cos(row['yaw']))
        def guaranteed_edge(row):
            return tire_reach_lower_bound(g,cfg['simulationOnly']['steerPivotY'],*row['course_axis_dots'])
        turn_overshoot = None if not endturn else endturn['s']+g['wheelbase_m']/2+g['wheel_radius_m']-course['length_m']
        finish_overshoot = None if not finish else g['wheelbase_m']/2+g['wheel_radius_m']-finish['s']
        max_y = max(abs(row['y']) for row in active); max_outer = max(abs(row['y'])+extent(row) for row in active)
        # Timing is from the first independent truth sample reaching the plane,
        # not the controller's wheel/tape estimate or the delayed status receipt.
        returned_at = next((row['truth']['t'] for row in transitions if row['state']=='RETURN' and row['truth']), math.inf)
        crossed = next((row for row in active if row['t']>returned_at and row['s']-guaranteed_edge(row)<=-course['tape_width_m']/2), None)
        final = poses[-1]
        far_turn_overshoot = None if turn_overshoot is None else turn_overshoot-course['tape_width_m']/2
        far_finish_overshoot = g['wheelbase_m']/2+g['wheel_radius_m']-final['s']-course['tape_width_m']/2
        checks = dict(explicit_prestart_zero=result['prestart_zero_commands'],done=last.get('state')=='DONE',
            zero_contacts=monitor.collisions==0 and monitor.contact_messages>0,all_wheels_inside=max_outer<course['lane_width_m']/2,
            turn_plane_independent=bool(endturn and endturn['s']+guaranteed_edge(endturn)>=course['length_m']+course['tape_width_m']/2),
            finish_plane_independent=bool(final and final['s']-guaranteed_edge(final)<=-course['tape_width_m']/2),
            bounded_turn_overshoot=far_turn_overshoot is not None and .17<=far_turn_overshoot<=.45,
            bounded_finish_rest_overshoot=.17<=far_finish_overshoot<=.45,
            stopped_before_reverse=bool(endturn and abs(endturn['vx'])<.04 and abs(endturn['wz'])<.06),
            real_time=.94<=result['real_time_factor']<=1.06,
            front_uphill_commands=any(r['v']>1. for r in monitor.commands) if a.speed_fraction==1 else True,
            rear_return_commands=any(r['v']< -1. for r in monitor.commands) if a.speed_fraction==1 else True)
        checks['actual_steering_modes']=all(row['mode']==('rear' if row['state'] in ('RETURN','FINISH') else 'front') for row in mode_checks if row['state']!='DONE') and any(row['state']=='RETURN' for row in mode_checks)
        if a.drop_lane:
            dropped_commands=[r for r in monitor.commands if drop_start is not None and drop_start+.3<r['t']<drop_end]
            checks['lane_dropout_stop_straight']=bool(dropped_commands) and all(r['v']==r['w']==0. for r in dropped_commands)
            checks['lane_dropout_recovery']=any(row['reason']=='lane lost' for row in statuses) and last.get('state')=='DONE'
        for key,target in dict(wheel=25,imu=25,scan=10,front=30,rear=30).items():
            stamps=monitor.stamps[key]; hz=(len(stamps)-1)/(stamps[-1]-stamps[0]); checks[key+'_rate']=abs(hz-target)<max(.5,.05*target)
        gaps={}
        for key,rows in {**monitor.arrivals, 'commands':[r['wall'] for r in monitor.commands]}.items():
            values=sorted(b-a for a,b in zip(rows,rows[1:])); gaps[key]=values[min(len(values)-1,int(.95*len(values)))] if values else None
            checks[key+'_arrival_gap']=gaps[key] is not None and gaps[key]<(.15 if key=='scan' else .07 if key in ('front','rear') else .08)
        result.update(success=all(checks.values()),checks=checks,finish_time_s=None if crossed is None else crossed['t']-began,
            controller_estimated_finish_time_s=last.get('finish_s'),drop_start_s=drop_start,drop_end_s=drop_end,
            arrival_gap_p95_wall_s=gaps,
            maximum_lane_centre_deviation_m=max_y,maximum_swept_footprint_edge_m=max_outer,
            turnaround_rest_overshoot_m=turn_overshoot,finish_command_overshoot_m=finish_overshoot,
            turnaround_far_edge_overshoot_m=far_turn_overshoot,finish_rest_far_edge_overshoot_m=far_finish_overshoot,
            final_stop_rear_overshoot_m=g['wheelbase_m']/2+g['wheel_radius_m']-poses[-1]['s'],
            collision_steps=monitor.collisions,transitions=transitions,mode_readbacks=mode_checks,last_status=last,
            independent_plane_check='Conservative tire reach lower bound from full 3D truth axes, source wheelbase/radius/track/derived inner lock and actual CAD spindle sweep; nominal overshoot separately uses straight wheel envelope')
    except Exception as exc: result['error']=str(exc)
    finally:
        for child in reversed(children):
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:child.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        for log in logs: log.close()
        monitor.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        (output/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        (output/'trace.json').write_text(json.dumps(dict(poses=poses,statuses=statuses,commands=monitor.commands)))
        print(json.dumps(result,indent=2))
    if not result['success']:raise SystemExit(1)


if __name__=='__main__':main()
