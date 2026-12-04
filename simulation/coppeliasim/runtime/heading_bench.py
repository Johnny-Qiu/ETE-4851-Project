"""Native closed-loop test of the actual read-only real-car HeadingHold class.

Exports FW9-compatible synthetic CSVs + independent truth for the real Replay
adapter and installed EKF. IMU is ideal relative heading with constant offset;
no calibrated noise, magnetic or hill-load claim.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROOT=Path(__file__).resolve().parents[3]
for package in ('robot_hardware','robot_navigation','robot_description'):sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from robot_hardware.drive_model import DriveModel
from robot_hardware.heading_hold import HeadingHold
from robot_hardware.odometry import WheelOdometry
from robot_navigation.calibration import profile


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--port',type=int,default=23010);a=p.parse_args()
    out=Path(a.output).resolve();out.mkdir(parents=True,exist_ok=True)
    g=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text());setup=json.loads((ROOT/'johnny/config/drive_setup.json').read_text())
    with (ROOT/'johnny/test_logs/2026-12-01_j4c_turn_hold/j4c_turn_hold.csv').open() as f:heading_offset=float(next(csv.DictReader(f))['H'])
    s=RemoteAPIClient(port=a.port).require('sim');scene=ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'
    if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    runs=[]
    def stop():
        if s.getSimulationState()!=s.simulation_stopped:s.stopSimulation();s.setStepping(False)
        while s.getSimulationState()!=s.simulation_stopped:time.sleep(.01)
    try:
        for direction in (1,-1):
            for drift in (-31.,31.):
                for enabled in (False,True):
                    name=f'{"forward" if direction>0 else "reverse"}_{"positive" if drift>0 else "negative"}_{"hold" if enabled else "baseline"}'
                    s.loadScene(str(scene));body=s.getObject('/AGV');base=s.getObject('/AGV/base_link')
                    # Explicit clear-space fixture, shifted from the field posts.
                    pose=s.getObjectPose(body,-1);pose[0]=0.;pose[1]=0.;pose[3:]=[0.,0.,0.,1.];s.setObjectPose(body,-1,pose)
                    cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'));cfg['plant']=profile(g,'pavement',drift_deg_per_5m=drift)
                    s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(cfg));s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(images=False,visualize=False)))
                    hold=HeadingHold();model=DriveModel(g,setup);wheel=WheelOdometry(g['encoder_counts_per_meter'],setup['encoder_forward_sign'])
                    speed=direction*g['drive_calibration']['pavement']['throttle_speed_mps'][-1][1]
                    rows=[];truth=[];delta=0.;last_stamp=-1.;last_cmd=-1.;began=None;released=None;release_truth=None;path=0.;previous=None;peak_correction=0.;slip_samples=0;mean_distance=0.;rear_distance=0.;rejected_distance=0.
                    s.setStepping(True);s.startSimulation()
                    while s.getSimulationTime()<8.:
                        now=s.getSimulationTime()
                        state=s.unpackTable(s.readCustomDataBlock(body,'SIM_STATE')) if now>0 else None
                        if state:
                            q=state['pose'][3:];yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
                        else:yaw=0.
                        if now-last_cmd>=1/g['command_rate_hz']-.001:
                            last_cmd=now
                            v=speed if now>=.4 and released is None else 0.
                            if v and began is None:began=now
                            correction=hold.correction(v,0.,yaw,.04,model) if enabled else 0.
                            peak_correction=max(peak_correction,abs(correction));w=model.yaw_rate(v,correction)
                            s.writeCustomDataBlock(body,'TWIST_COMMAND',s.packTable(dict(time=now,vx=v,vy=0.,wz=w,steer_mode='4ws')))
                        s.step();state=s.unpackTable(s.readCustomDataBlock(body,'SIM_STATE'));stamp=state['time']
                        if stamp==last_stamp:continue
                        last_stamp=stamp;pose=state['pose'];q=pose[3:];yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
                        if previous:path+=math.dist(pose[:2],previous)
                        previous=pose[:2]
                        if path>=5. and released is None:released=stamp;release_truth=dict(t=stamp,x=pose[0],y=pose[1],yaw=yaw)
                        # Native SIM_STATE already uses FW9 negative-forward counts.
                        count1=round(state['frontEncoderCounts'])%65536
                        count2=round(state['rearEncoderCounts'])%65536
                        rear_v=state['rearEncoderVx']
                        delta=math.atan(state['wheelWz']*g['wheelbase_m']/(2*rear_v)) if abs(rear_v)>.001 else 0.
                        steering=model.steering_for(delta)
                        s1=round(setup['front_center_us']+setup['front']*steering*setup['travel_us'])
                        s2=round(setup['rear_center_us']+setup['rear']*steering*setup['travel_us'])
                        row=dict(t=stamp,E1=count1,E2=count2,S1=s1,S2=s2,H=(-math.degrees(yaw)+heading_offset)%360,VALID='1',ERR='000')
                        rows.append(row);truth.append(dict(t=stamp,x=pose[0],y=pose[1],yaw=yaw,vx=state['modelVx'],front_extra_m=state['modelFrontExtra']))
                        if wheel.update(stamp,count1,count2,delta,model):
                            slip_samples+=int(wheel.slipping);dt=1/g['telemetry_rate_hz']
                            mean_distance+=sum(wheel.axle_speeds)/2*dt;rear_distance+=wheel.axle_speeds[1]*dt;rejected_distance+=wheel.v*dt
                        if released and stamp-released>1.:break
                    sensor=s.getObject('/AGV/LyricalSensors')
                    sensor_state=s.callScriptFunction('bridgeExchange',sensor,{},None)
                    collisions=sensor_state['collision_steps']
                    stop()
                    checks=dict(five_meters=path>=5.,finite=all(math.isfinite(r[k]) for r in truth for k in ('x','y','yaw','vx')),
                        zero_contacts=collisions==0,stopped=abs(truth[-1]['vx'])<.02,source_j6=cfg['plant']['steering_center_to_lock_s']==.21,
                        full_launch_slip=abs(abs(truth[-1]['front_extra_m'])-g['drive_calibration']['front_launch_extra_distance_m'])<.002)
                    if enabled:checks.update(heading=abs(truth[-1]['yaw'])<math.radians(2.),lateral=abs(truth[-1]['y'])<.12)
                    else:checks['measured_drift_exercised']=abs(truth[-1]['yaw'])>math.radians(20.)
                    run=dict(case=name,enabled=enabled,direction=direction,drift_deg_per_5m=drift,checks=checks,success=all(checks.values()),
                        path_m=path,final_truth=truth[-1],release_truth=release_truth,maximum_abs_y_m=max(abs(r['y']) for r in truth),peak_correction_deg=math.degrees(peak_correction),
                        slipping_samples=slip_samples,mean_encoder_distance_m=mean_distance,rear_encoder_distance_m=rear_distance,slip_rejected_distance_m=rejected_distance,collision_steps=collisions)
                    directory=out/name;directory.mkdir(parents=True,exist_ok=True)
                    with (directory/'telemetry.csv').open('w',newline='') as f:
                        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
                    (directory/'truth.json').write_text(json.dumps(truth))
                    runs.append(run);result=dict(success=all(r['success'] for r in runs),completed=len(runs),required=8,runs=runs,
                        source_heading_hold_sha256=hashlib.sha256((ROOT/'ros2_ws/src/robot_hardware/robot_hardware/heading_hold.py').read_bytes()).hexdigest(),
                        imu_model='Ideal heading plus first j4c H offset; no calibrated noise, no magnetic correction; physical native plant enforces source J6 and slip',
                        launch_policy='Full speed step to exercise measured slip; base_node optional 0.3s throttle ramp is not included',
                        quality_targets=dict(stopped_heading_deg=2.,maximum_lateral_m=.12),
                        execution_success=all(all(r['checks'][k] for k in ('five_meters','finite','zero_contacts','stopped','source_j6','full_launch_slip')) for r in runs))
                    (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(run),flush=True)
    finally:stop();s.loadScene(str(scene))
    if not result['success']:raise SystemExit(1)


if __name__=='__main__':main()
