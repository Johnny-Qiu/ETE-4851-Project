"""Native physical steering-mode check using the shared lock and wheelbase."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROOT=Path(__file__).resolve().parents[3]
for package in ('robot_navigation','robot_description'):sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from robot_navigation.calibration import profile


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=23010);p.add_argument('--output',required=True);a=p.parse_args()
    s=RemoteAPIClient(port=a.port).require('sim');scene=ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'
    if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    g=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text());rows=[]
    def stop():
        if s.getSimulationState()!=s.simulation_stopped:s.stopSimulation();s.setStepping(False)
        while s.getSimulationState()!=s.simulation_stopped:time.sleep(.01)
    try:
        for mode,direction in (('4ws',1),('front',1),('rear',1),('rear',-1)):
            s.loadScene(str(scene));body=s.getObject('/AGV');base=s.getObject('/AGV/base_link');sensor=s.getObject('/AGV/LyricalSensors')
            cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'));cfg['plant']=profile(g,'pavement',drift_deg_per_5m=0.)
            s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(cfg));s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(images=False,visualize=False)))
            for name,file in (('LyricalBase','base.lua'),('LyricalSensors','sensors.lua')):
                s.setScriptStringParam(s.getObject('/AGV/'+name),s.scriptstringparam_text,(ROOT/'simulation/coppeliasim/lua'/file).read_text())
            factor=2 if mode=='4ws' else 1;long_radius=g['wheelbase_m']/(factor*math.tan(math.radians(g['steering_lock_angle_deg'])))
            expected=long_radius if mode=='4ws' else math.hypot(long_radius,g['wheelbase_m']/2)
            v=direction*.4;w=v/long_radius;s.setStepping(True);s.startSimulation();dt=s.getSimulationTimeStep();samples=[];last=-1.
            for i in range(round(3./dt)):
                if i%2==0:s.writeCustomDataBlock(body,'TWIST_COMMAND',s.packTable(dict(time=s.getSimulationTime(),vx=v,vy=0.,wz=w,steer_mode=mode)))
                s.step();state=s.unpackTable(s.readCustomDataBlock(body,'SIM_STATE'))
                if state['time']>1.2 and state['time']!=last:
                    last=state['time'];vel=state['worldVelocity'];angular=state['worldAngularVelocity'];q=state['pose'][3:]
                    yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
                    old_curvature=0.
                    if mode=='4ws':
                        for name,delta in zip(state['jointNames'],state['jointPositions']):
                            if not name.endswith('_steer'):continue
                            xx=(1 if name.startswith('front') else -1)*g['wheelbase_m']/2
                            yy=(1 if '_left_' in name else -1)*cfg['simulationOnly']['steerPivotY']
                            old_curvature+=math.tan(delta)/(xx+yy*math.tan(delta))/4
                    samples.append(dict(radius=math.hypot(*vel[:2])/abs(angular[2]),vx=vel[0]*math.cos(yaw)+vel[1]*math.sin(yaw),
                                        vy=-vel[0]*math.sin(yaw)+vel[1]*math.cos(yaw),wz=angular[2],wheel_wz=state['wheelWz'],old_wheel_wz=state['wheelVx']*old_curvature))
            radius=sum(r['radius'] for r in samples)/len(samples);vx=sum(r['vx'] for r in samples)/len(samples);vy=sum(r['vy'] for r in samples)/len(samples)
            angles={name:value for name,value in zip(state['jointNames'],state['jointPositions']) if name.endswith('_steer')}
            locked='rear' if mode=='front' else 'front' if mode=='rear' else None
            errors=[abs(r['wheel_wz']-r['wz']) for r in samples]
            old_errors=[abs(r['old_wheel_wz']-r['wz']) for r in samples] if mode=='4ws' else []
            estimator_delta=max(abs(r['old_wheel_wz']-r['wheel_wz']) for r in samples) if mode=='4ws' else None
            checks=dict(radius=abs(radius-expected)<.04,signed_speed=direction*vx>.3 and direction*state['wheelVx']>.3,
                        mode=state['steerMode']==mode,locked_axle=not locked or max(abs(v) for k,v in angles.items() if k.startswith(locked))<.005,
                        # Wheel yaw is kinematic, not a gyro: retain ripple peaks
                        # and require small steady mean error plus default-mode parity.
                        yaw_feedback=sum(errors)/len(errors)<.04 and (estimator_delta is None or estimator_delta<.005),
                        zero_contacts=s.callScriptFunction('bridgeExchange',sensor)['collision_steps']==0)
            row=dict(mode=mode,direction=direction,expected_center_radius_m=expected,actual_center_radius_m=radius,actual_vx_mps=vx,actual_vy_mps=vy,yaw_feedback_error_max_rps=max(errors),yaw_feedback_error_mean_rps=sum(errors)/len(errors),legacy_4ws_error_max_rps=max(old_errors) if old_errors else None,legacy_4ws_estimator_delta_max_rps=estimator_delta,steering_angles_rad=angles,checks=checks,passed=all(checks.values()))
            rows.append(row);print(json.dumps(row),flush=True);stop()
    finally:stop();s.loadScene(str(scene))
    result=dict(passed=all(r['passed'] for r in rows),steering_center_to_lock_s=g['steering_center_to_lock_s'],crab_enabled=False,
                note='Single-axle centre path radius includes L/2 lateral-offset component; raw wheel odometry retains real-car vy=0 approximation; truth reports actual lateral motion.',runs=rows)
    Path(a.output).write_text(json.dumps(result,indent=2)+'\n')
    if not result['passed']:raise SystemExit(1)


if __name__=='__main__':main()
