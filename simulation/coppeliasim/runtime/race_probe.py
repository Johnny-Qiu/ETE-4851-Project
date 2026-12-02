"""Bounded live ROS race-scene probe; no race runner or auto-start."""
import argparse
import bisect
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from std_msgs.msg import String
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from acceptance import ROOT,Monitor,windows_path


def main():
    p=argparse.ArgumentParser();p.add_argument('--sim-host',required=True);p.add_argument('--port',type=int,default=23010)
    p.add_argument('--scene',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    if os.environ.get('WSL_DISTRO_NAME')!='AGV-Lyrical' or os.environ.get('ROS_DISTRO')!='lyrical':raise RuntimeError('AGV-Lyrical required')
    output=Path(a.output);output.mkdir(parents=True,exist_ok=True)
    client=RemoteAPIClient(host=a.sim_host,port=a.port);client.timeout=10;s=client.require('sim')
    if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    s.loadScene(windows_path(Path(a.scene)));body=s.getObject('/AGV');cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'))
    rclpy.init();monitor=Monitor();lanes={'front':[],'rear':[]}
    def lane(msg):
        value=json.loads(msg.data);value['wall']=time.monotonic();lanes[value['camera']].append(value)
    monitor.create_subscription(String,'/race/lane',lane,10);mode=monitor.create_publisher(String,'/drive/steer_mode',10)
    child=None;log=(output/'bridge.log').open('w');result=dict(success=False,course=cfg['race'],truth_localization=True,lane_source='ground_truth')
    try:
        child=subprocess.Popen(['ros2','launch','robot_navigation','sim.launch.py',f'geometry_file:={ROOT}/johnny/config/robot_geometry.json',f'lidar_mount_file:={ROOT}/johnny/config/lidar_mount.json',f'sim_host:={a.sim_host}',f'sim_port:={a.port}','native_pacer:=true','truth_localization:=true','race_lane_truth:=true','surface:=pavement'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        if not monitor.wait(lambda:monitor.pose is not None and all(len(v)>10 for v in lanes.values()),25):raise RuntimeError('Missing race pose/lane topics; inspect bridge.log')
        wall=time.monotonic();began=monitor.sim_time;start=monitor.pose;readback={}
        for name in ('front','rear','4ws'):
            for _ in range(2):mode.publish(String(data=name));monitor.velocity_for(0,0,1.)
            state=s.unpackTable(s.readCustomDataBlock(body,'SIM_STATE'));readback[name]=state['steerMode']
        monitor.spin(4.)
        result['real_time_factor']=(monitor.sim_time-began)/(time.monotonic()-wall)
        displacement=max(math.hypot(r['x']-monitor.samples[0]['x'],r['y']-monitor.samples[0]['y']) for r in monitor.samples)
        yaw_change=max(abs(math.atan2(math.sin(r['yaw']-monitor.samples[0]['yaw']),math.cos(r['yaw']-monitor.samples[0]['yaw']))) for r in monitor.samples)
        # Allow sub-centimetre rigid-body settling on the grade, not drive commands.
        checks=dict(no_prestart_drive=all(abs(r['v'])<1e-8 and abs(r['w'])<1e-8 for r in monitor.commands) and displacement<.01 and yaw_change<.01,zero_contacts=monitor.collisions==0 and monitor.contact_messages>0,
                    steering_mode_topic=all(k==v for k,v in readback.items()),real_time=.95<=result['real_time_factor']<=1.05)
        result['steering_mode_readback']=readback;result['lane_topics']={}
        result.update(maximum_planar_settling_m=displacement,maximum_yaw_settling_rad=yaw_change,
                      peak_rest_twist_mps=max(abs(r['v']) for r in monitor.samples),peak_rest_twist_rps=max(abs(r['w']) for r in monitor.samples))
        for name,rows in lanes.items():
            stamps=[r['stamp'] for r in rows];hz=(len(stamps)-1)/(stamps[-1]-stamps[0]);gaps=sorted(b['wall']-a['wall'] for a,b in zip(rows,rows[1:]));p95=gaps[min(len(gaps)-1,int(.95*len(gaps)))]
            camera_stamps=sorted(monitor.stamps[name]);differences=[]
            for stamp in stamps:
                index=bisect.bisect_left(camera_stamps,stamp)
                differences.append(min(abs(stamp-camera_stamps[i]) for i in (index-1,index) if 0<=i<len(camera_stamps)))
            # ROS sec/nanosec representation truncates sub-nanosecond float tails.
            paired=sum(value<2e-9 for value in differences)/len(differences)
            checks[name+'_lane_rate']=abs(hz-30.)<1.5;checks[name+'_lane_delivery']=p95<.07
            checks[name+'_paired_camera_stamps']=paired>.95
            checks[name+'_contract']=all(r.get('source')=='ground_truth' and r['lane_width_m']==1.524 and r['confidence']>=.5 for r in rows)
            result['lane_topics'][name]=dict(hz=hz,arrival_gap_p95_wall_s=p95,paired_camera_fraction=paired,paired_stamp_error_max_ns=max(value for value in differences if value<2e-9)*1e9,last=rows[-1])
        for key,target in dict(wheel=25,imu=25,scan=10,front=30,rear=30).items():
            stamps=monitor.stamps[key];hz=(len(stamps)-1)/(stamps[-1]-stamps[0]);checks[key+'_sensor_rate']=abs(hz-target)<max(.5,.05*target)
        result.update(success=all(checks.values()),checks=checks,collision_steps=monitor.collisions,initial_pose=start,final_pose=monitor.pose)
    except Exception as exc:result['error']=str(exc)
    finally:
        if child and child.poll() is None:
            os.killpg(child.pid,signal.SIGINT)
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        log.close();monitor.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        (output/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        (output/'trace.json').write_text(json.dumps(dict(samples=monitor.samples,commands=monitor.commands,lanes=lanes)))
        print(json.dumps(result,indent=2))
    if not result['success']:raise SystemExit(1)


if __name__=='__main__':main()
