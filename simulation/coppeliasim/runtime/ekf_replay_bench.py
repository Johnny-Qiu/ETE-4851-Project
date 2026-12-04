"""Accelerated timestamp-preserving replay through installed robot_localization.

Reuses robot_bringup.Replay.publish verbatim (read-only), plus actual heading
hold in shadow mode. No serial, base node, simulator or hardware command output.
"""
import argparse
import csv
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rosgraph_msgs.msg import Clock
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
from robot_bringup.replay_log import Replay
from robot_hardware.drive_model import DriveModel
from robot_hardware.odometry import WheelOdometry,compass_to_yaw
from robot_hardware.heading_hold import HeadingHold

ROOT=Path(__file__).resolve().parents[3]


def load_rows(path,t0=0.,t1=1e12):
    opener=gzip.open if path.suffix=='.gz' else open
    with opener(path,'rt') as f:rows=[row for row in csv.DictReader(f) if t0<=float(row['t'])<=t1]
    if len(rows)<2:raise ValueError('At least two source rows required')
    if any(float(b['t'])<=float(a['t']) for a,b in zip(rows,rows[1:])):raise ValueError('Nonmonotonic source timestamps')
    return rows


def run_case(case,out,speed):
    rows=load_rows(Path(case['file']),case.get('t0',0.),case.get('t1',1e12));origin=float(rows[0]['t']);duration=float(rows[-1]['t'])-origin
    g=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text());setup=json.loads((ROOT/'johnny/config/drive_setup.json').read_text())
    rclpy.init();node=Node('ekf_replay_bench');clock=node.create_publisher(Clock,'/clock',10)
    filtered=[];wallarrivals=[];yaw_total=0.;prev_yaw=None
    def observe(msg):
        nonlocal yaw_total,prev_yaw
        q=msg.pose.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if prev_yaw is not None:yaw_total+=math.atan2(math.sin(yaw-prev_yaw),math.cos(yaw-prev_yaw))
        prev_yaw=yaw
        filtered.append(dict(t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,x=msg.pose.pose.position.x,y=msg.pose.pose.position.y,yaw=yaw,
            vx=msg.twist.twist.linear.x,wz=msg.twist.twist.angular.z,covariance_diagonal=[msg.pose.covariance[i*7] for i in range(6)]))
        wallarrivals.append(time.monotonic())
    node.create_subscription(Odometry,'/odometry/filtered',observe,100)
    wheelpub=node.create_publisher(Odometry,'/wheel/odometry',10);imupub=node.create_publisher(Imu,'/imu/data',10)
    broadcaster=StaticTransformBroadcaster(node);tf=TransformStamped();tf.header.frame_id='base_link';tf.child_frame_id='imu_link';tf.transform.rotation.w=1.;broadcaster.sendTransform(tf)
    stamp=100.
    replay=SimpleNamespace(geometry=g,setup=setup,model=DriveModel(g,setup),odom=WheelOdometry(g['encoder_counts_per_meter'],setup['encoder_forward_sign']),
        odom_pub=wheelpub,imu_pub=imupub,prev_h=None,imu_total=0.,wheel_yaw_total=0.,get_parameter=lambda _:SimpleNamespace(value=.001),
        get_clock=lambda:SimpleNamespace(now=lambda:Time(nanoseconds=round(stamp*1e9))))
    hold=HeadingHold();shadow=[];parameter=node.create_client(GetParameters,'/ekf_filter_node/get_parameters')
    child=None;log=(out/(case['name']+'.log')).open('w');result=dict(case=case,success=False,source_rows=len(rows),source_duration_s=duration)
    def publish_clock(value):
        message=Clock();message.clock=Time(nanoseconds=round(value*1e9)).to_msg();clock.publish(message)
    try:
        child=subprocess.Popen(['ros2','run','robot_localization','ekf_node','--ros-args','--params-file',str(ROOT/'ros2_ws/src/robot_bringup/config/ekf.yaml'),'-p','use_sim_time:=true'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            publish_clock(100.);rclpy.spin_once(node,timeout_sec=.02)
            if wheelpub.get_subscription_count() and imupub.get_subscription_count() and parameter.service_is_ready():break
        if not wheelpub.get_subscription_count() or not imupub.get_subscription_count():raise RuntimeError('EKF input discovery timed out')
        # Leave transform discovery/clock callbacks time to settle before row zero.
        deadline=time.monotonic()+.4
        while time.monotonic()<deadline:publish_clock(100.);rclpy.spin_once(node,timeout_sec=.01)
        request=GetParameters.Request();request.names=['use_sim_time','imu0_differential','imu0_relative','frequency','two_d_mode']
        future=parameter.call_async(request)
        i=0;simtime=0.;began=time.monotonic()
        while simtime<=duration+.6:
            publish_clock(100.+simtime)
            while i<len(rows) and float(rows[i]['t'])-origin<=simtime+1e-9:
                row=rows[i];stamp=100.+float(row['t'])-origin
                Replay.publish(replay,row)
                previous=float(rows[i-1]['t']) if i else float(row['t'])
                yaw=compass_to_yaw(float(row['H'])) if row['VALID']=='1' and row['ERR']=='000' else None
                correction=hold.correction(replay.odom.v,replay.odom.wz,yaw,max(0.,float(row['t'])-previous),replay.model)
                shadow.append(dict(t=float(row['t']),correction_rad=correction,active=hold.target is not None,slipping=replay.odom.slipping))
                i+=1
            rclpy.spin_once(node,timeout_sec=.0001)
            # Drain queued output without advancing input timestamps.
            rclpy.spin_once(node,timeout_sec=0.)
            simtime+=.02
            delay=simtime/speed-(time.monotonic()-began)
            if delay>0:time.sleep(delay)
        deadline=time.monotonic()+.2
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
        if not filtered:raise RuntimeError('No EKF output')
        fields={1:'bool_value',2:'integer_value',3:'double_value'}
        readback={name:getattr(value,fields[value.type]) for name,value in zip(request.names,future.result().values)} if future.done() else {}
        final=filtered[-1];imu_turn=math.radians(-replay.imu_total)
        checks=dict(all_rows_replayed=i==len(rows),finite=all(math.isfinite(row[k]) for row in filtered for k in ('x','y','yaw','vx','wz')),
            positive_covariance=all(all(math.isfinite(v) and v>=0. for v in row['covariance_diagonal']) for row in filtered),
            differential_imu=readback.get('imu0_differential') is True and readback.get('imu0_relative') is False,
            output_covers_recording=filtered[-1]['t']-filtered[0]['t']>=duration-.2,
            imu_turn_consistency=abs(yaw_total-imu_turn)<max(math.radians(5),abs(imu_turn)*.05))
        if 'tape_m' in case:checks['tape_distance']=abs(math.hypot(final['x'],final['y'])-case['tape_m'])<=.10*case['tape_m']
        if case['name']=='j4c_hand_turns':
            checks['stationary_position']=math.hypot(final['x'],final['y'])<.05
            checks['three_manual_quarter_turns']=250<abs(math.degrees(yaw_total))<290
        truth=None
        if 'truth_file' in case:
            truth=json.loads(Path(case['truth_file']).read_text())[-1]
            error=math.hypot(final['x']-truth['x'],final['y']-truth['y'])
            checks['simulation_final_position']=error<.15
            checks['simulation_final_heading']=abs(math.atan2(math.sin(final['yaw']-truth['yaw']),math.cos(final['yaw']-truth['yaw'])))<math.radians(3)
            result['final_position_error_m']=error
        result.update(success=all(checks.values()),checks=checks,parameter_readback=readback,filtered_samples=len(filtered),
            final_ekf=final,ekf_turn_deg=math.degrees(yaw_total),imu_turn_deg=math.degrees(imu_turn),wheel_turn_deg=math.degrees(replay.wheel_yaw_total),
            wheel_only_xy=[replay.odom.x,replay.odom.y],shadow_heading_hold=dict(active_samples=sum(row['active'] for row in shadow),
            peak_correction_deg=math.degrees(max(abs(row['correction_rad']) for row in shadow)),slip_rejected_samples=sum(row['slipping'] for row in shadow)),
            truth=truth,replay_speed_requested=speed,wall_duration_s=time.monotonic()-began,
            note='Real CSV: no pose truth except stated tape/manual turns; shadow corrections are counterfactual, not closed-loop field results. Synthetic CSV: independent native truth.')
    except Exception as exc:result['error']=str(exc)
    finally:
        if child and child.poll() is None:
            os.killpg(child.pid,signal.SIGINT)
            try:child.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        log.close();node.destroy_node();rclpy.shutdown()
        (out/(case['name']+'.json')).write_text(json.dumps(result,indent=2)+'\n')
        (out/(case['name']+'_trace.json')).write_text(json.dumps(filtered))
    return result


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--native-inputs');p.add_argument('--speed',type=float,default=10.);a=p.parse_args()
    if os.environ.get('WSL_DISTRO_NAME')!='AGV-Lyrical' or os.environ.get('ROS_DOMAIN_ID')!='118':raise RuntimeError('Dedicated AGV-Lyrical/domain118 required')
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    source=ROOT/'johnny/test_logs/2026-11-30_outdoor'
    cases=[dict(name=f'j2_tape_{i}',file=str(source/'j2_distance.csv.gz'),t0=t0,t1=t1,tape_m=tape) for i,t0,t1,tape in [(1,1705.,1725.,4.616),(2,1854.,1873.,4.394),(3,1941.,1962.,4.877)]]
    cases += [dict(name='j1_circles',file=str(source/'j1_circles.csv.gz'),t0=454.,t1=490.),dict(name='j4c_hand_turns',file=str(ROOT/'johnny/test_logs/2026-12-01_j4c_turn_hold/j4c_turn_hold.csv'))]
    if a.native_inputs:
        for directory in sorted(Path(a.native_inputs).iterdir()):
            if directory.is_dir():cases.append(dict(name='native_'+directory.name,file=str(directory/'telemetry.csv'),truth_file=str(directory/'truth.json')))
    results=[]
    for case in cases:
        path=out/(case['name']+'.json')
        result=json.loads(path.read_text()) if path.exists() else run_case(case,out,a.speed)
        result['input_sha256']=hashlib.sha256(Path(case['file']).read_bytes()).hexdigest()
        if 'truth_file' in case:result['truth_sha256']=hashlib.sha256(Path(case['truth_file']).read_bytes()).hexdigest()
        results.append(result)
        summary=dict(success=all(row['success'] for row in results),completed=len(results),required=len(cases),runs=results,
            source_sha256={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in ['ros2_ws/src/robot_bringup/robot_bringup/replay_log.py','ros2_ws/src/robot_bringup/config/ekf.yaml','ros2_ws/src/robot_hardware/robot_hardware/heading_hold.py','johnny/config/robot_geometry.json','johnny/config/drive_setup.json']})
        (out/'result.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(dict(case=case['name'],success=result['success'],error=result.get('error'),checks=result.get('checks'))),flush=True)
    if not summary['success']:raise SystemExit(1)


if __name__=='__main__':main()
