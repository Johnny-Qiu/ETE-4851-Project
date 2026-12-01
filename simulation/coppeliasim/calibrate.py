"""Native CoppeliaSim profile acceptance; no ROS, hardware or truth localization.

Requires the dedicated stopped scene server used by build_scene.py. Reports actual
rigid-body speeds/pose separately from model outputs. J6 comes from shared geometry.
"""
from pathlib import Path
import argparse
import json
import math
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/robot_navigation'))
from robot_navigation.calibration import profile, interpolate, steps_due


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--port',type=int,default=23010)
    parser.add_argument('--simulation-step',type=float,choices=[.01,.02])
    args=parser.parse_args()
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    s=RemoteAPIClient(port=args.port).require('sim')
    here=Path(__file__).resolve().parent
    assert s.getSimulationState()==s.simulation_stopped
    s.loadScene(str(here/'scenes/AGV_Events34_Lyrical.ttt'))
    body=s.getObject('/AGV');base=s.getObject('/AGV/base_link')
    cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'))
    saved_cfg=json.loads(json.dumps(cfg))
    if args.simulation_step is not None:cfg['simulationOnly']['simulationTimeStep']=args.simulation_step
    dt=cfg['simulationOnly'].get('simulationTimeStep',.01)
    pose=s.getObjectPose(body,-1)
    results=[];checks={}
    def stop():
        s.stopSimulation();s.setStepping(False)
        deadline=time.monotonic()+5
        while s.getSimulationState()!=s.simulation_stopped:
            if time.monotonic()>deadline:raise RuntimeError('simulation did not stop')
            time.sleep(.01)
    def start(surface, drift=0):
        cfg['plant']=profile(cfg['geometry'],surface,drift_deg_per_5m=drift)
        s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(cfg))
        s.setObjectPose(body,-1,pose)
        s.writeCustomDataBlock(body,'TWIST_COMMAND',b'')
        s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(images=False)))
        s.setStepping(True);s.startSimulation()
        assert abs(s.getFloatParam(s.floatparam_simulation_time_step)-dt)<1e-8
        assert abs(s.getFloatProperty(s.handle_scene,'dynamicsStepSize')-.005)<1e-8
    def step(vx=0.,wz=0.):
        t=s.getSimulationTime()
        s.writeCustomDataBlock(body,'TWIST_COMMAND',s.packTable(dict(time=t,vx=vx,vy=0.,wz=wz)))
        s.step()
        return s.unpackTable(s.readCustomDataBlock(body,'SIM_STATE'))
    try:
        for surface in ('pavement','grass'):
            for throttle in ((.25,.5,.75,1.,-1.) if surface=='pavement' else (.5,1.,-1.)):
                start(surface);p=cfg['plant'];target=interpolate(p['throttle_speed_mps'],throttle)
                origin=s.getObjectPosition(base,-1);initial_yaw=s.getObjectOrientation(base,-1)[2]
                speeds=[];reach90=None
                for i in range(round(2.52/dt)):
                    state=step(target)
                    velocity=s.getObjectVelocity(body)[0]
                    speed=math.hypot(*velocity[:2])
                    if speed>=.9*abs(target) and reach90 is None:reach90=s.getSimulationTime()
                    if i*dt>=2:speeds.append(speed)
                actual=sum(speeds)/len(speeds)
                yaw=s.getObjectOrientation(base,-1)[2]
                signed_speed=velocity[0]*math.cos(yaw)+velocity[1]*math.sin(yaw)
                begin=s.getObjectPosition(base,-1);released=s.getSimulationTime()
                signed_distance=(begin[0]-origin[0])*math.cos(initial_yaw)+(begin[1]-origin[1])*math.sin(initial_yaw)
                stopped=None
                for i in range(round(1/dt)):
                    step()
                    if stopped is None and math.hypot(*s.getObjectVelocity(body)[0][:2])<.005:stopped=s.getSimulationTime()-released
                distance=math.dist(begin[:2],s.getObjectPosition(base,-1)[:2])
                row=dict(surface=surface,throttle=throttle,target_mps=target,actual_mps=actual,signed_actual_mps=signed_speed,signed_displacement_m=signed_distance,wheel_feedback_mps=state['wheelVx'],time90_s=reach90,coast_distance_m=distance,coast_time_to_005mps_s=stopped,front_extra_m=state['modelFrontExtra'])
                results.append(row)
                key=f'{surface}_{throttle}'
                checks[key+'_speed']=abs(actual-abs(target))<.04
                checks[key+'_physical_direction']=target*signed_speed>0 and target*signed_distance>.01
                checks[key+'_wheel_direction']=target*state['wheelVx']>0
                checks[key+'_time90']=reach90 is not None and abs(reach90-.5)<.10
                checks[key+'_slip']=abs(abs(row['front_extra_m'])-(.07 if abs(throttle)>=.75 else 0))<.006
                if abs(throttle)==1:
                    checks[key+'_coast_distance']=abs(distance-p['coast_stop_distance_m'])<.025
                    checks[key+'_coast_time']=stopped is not None and abs(stopped-p['coast_stop_time_s'])<.12
                stop()
        drift_results=[]
        for drift in (-31.,-7.,7.,31.):
            start('grass',drift)
            first=s.getObjectOrientation(base,-1)[2];travel=0.;previous=s.getObjectPosition(base,-1)
            for i in range(round(8.5/dt)):
                step(.8)
                current=s.getObjectPosition(base,-1);travel+=math.dist(previous[:2],current[:2]);previous=current
                if travel>=5:break
            yaw=s.getObjectOrientation(base,-1)[2]-first
            measured=math.degrees(math.atan2(math.sin(yaw),math.cos(yaw)))*5/travel
            drift_results.append(dict(requested_deg_per_5m=drift,actual_deg_per_5m=measured))
            checks[f'drift_{drift}']=abs(measured-drift)<3
            stop()
        turns=[]
        expected_radius=cfg['geometry']['wheelbase_m']/(2*math.tan(math.radians(cfg['geometry']['steering_lock_angle_deg'])))
        for direction in (-1,1):
            start('grass',0);radii=[]
            for i in range(round(4/dt)):
                step(.4,direction*.4/expected_radius)
                if i*dt>1.5:
                    v,w=s.getObjectVelocity(body)
                    radii.append(math.hypot(*v[:2])/abs(w[2]))
            radius=sum(radii)/len(radii)
            turns.append(dict(direction=direction,radius_m=radius,expected_radius_m=expected_radius))
            checks[f'full_lock_radius_{direction}']=abs(radius-expected_radius)<.02
            stop()
        start('grass',0);wall=time.monotonic();elapsed=0.
        while time.monotonic()-wall<2:
            due=steps_due(time.monotonic()-wall,elapsed,dt)
            if not due:time.sleep(.001);continue
            for _ in range(due):step()
            elapsed=s.getSimulationTime()
        ratio=elapsed/(time.monotonic()-wall)
        checks['native_wall_pacing']=abs(ratio-1)<.05
        stop()
        result=dict(passed=all(checks.values()),checks=checks,runs=results,drift=drift_results,turning=turns,wall_time_ratio=ratio,simulation_step_s=dt,newton_dynamics_step_s=.005,
                    steering_speed_measured=cfg['plant']['steering_speed_measured'],steering_center_to_lock_s=cfg['plant']['steering_center_to_lock_s'],
                    ros_bridge_pacing_tested=False,mppi_tested=False,
                    launch_slip_model='front encoder over-read injection, not measured contact friction')
        (here/'reports/calibration.json').write_text(json.dumps(result,indent=2))
        print(json.dumps(result,indent=2))
        if not result['passed']:raise SystemExit(1)
    finally:
        if s.getSimulationState()!=s.simulation_stopped:stop()
        s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(saved_cfg))


if __name__=='__main__':main()
