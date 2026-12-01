"""Small native smoke test; intentionally no MPPI or turning-radius tuning."""
from pathlib import Path
import argparse,json,math,time


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=23010);args=p.parse_args()
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    from PIL import Image
    here=Path(__file__).resolve().parent;s=RemoteAPIClient(port=args.port).require('sim')
    assert s.getSimulationState()==s.simulation_stopped
    s.loadScene(str(here/'scenes/AGV_Events34_Lyrical.ttt'));body=s.getObject('/AGV');base=s.getObject('/AGV/base_link')
    read=lambda key:s.unpackTable(s.readCustomDataBlock(body,key))
    cfg=read('LYRICAL_CONFIG');g=cfg['geometry'];tests={};centres=[];tilt=[];feedback_times=set();scan_times=set();image_times=set();imu_times=set()
    for tag in ['FrontLeft','FrontRight','RearLeft','RearRight']:
        h=s.getObject('/AGV/'+tag+'Steer/'+tag+'KnuckleBody/'+tag+'Wheel');centres.append(s.getObjectPosition(h,base))
    tests['wheelbase_matches_source']=abs(centres[0][0]-centres[2][0]-g['wheelbase_m'])<1e-7
    tests['track_matches_source']=abs(centres[0][1]-centres[1][1]-g['track_width_m'])<1e-7
    tests['wheel_radius_height']=all(abs(v[2]-g['wheel_radius_m'])<1e-7 for v in centres)
    physical=[h for h in s.getObjectsInTree(body,s.sceneobject_shape,0) if s.getObjectInt32Param(h,s.shapeintparam_static)==0]
    tests['mass_matches_source']=abs(sum(s.getShapeMass(h) for h in physical)-g['mass_kg'])<1e-7
    visuals=[h for h in s.getObjectsInTree(body,s.sceneobject_shape,0) if s.getObjectAlias(h).endswith('WheelAndTireVisual')]
    tests['four_combined_tire_wheel_objects']=len(visuals)==4
    s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(images=True,cameraHz=5)))
    s.setStepping(True);s.startSimulation()
    dt=s.getFloatParam(s.floatparam_simulation_time_step)
    try:
        def steps(n,command=None):
            for i in range(round(n*.01/dt)):
                if command is not None:
                    vx,vy,wz=command;s.writeCustomDataBlock(body,'TWIST_COMMAND',s.packTable(dict(time=s.getSimulationTime(),vx=vx,vy=vy,wz=wz)))
                s.step()
                if True:
                    tilt.append(max(abs(v) for v in s.getObjectOrientation(body,-1)[:2]));feedback_times.add(read('SIM_STATE')['time']);scan_times.add(read('SCAN')['time']);image_times.add(read('IMAGES')['time']);imu_times.add(read('IMU')['time'])
        steps(130)
        start=s.getObjectPosition(base,-1)
        steps(220,(.12,0.,0.));finish=s.getObjectPosition(base,-1);distance=math.dist(start[:2],finish[:2]);tests['straight_drive_moves']=distance>.15
        steps(140);tests['watchdog_stops']=math.hypot(*s.getObjectVelocity(body)[0][:2])<.01
        steps(100,(.12,0.,.2));tests['measured_lock_turn_accepted']='UNMEASURED_LOCK_ANGLE' not in read('SIM_STATE')['status'] and abs(read('SIM_STATE')['commandWz'])>0
        tests['stable_upright']=max(tilt)<.08
        scan=read('SCAN');tests['actual_lidar_returns']=scan['returns']>0 and scan['nearest']<12
        tests['raw_scan_preserves_sensor_frame']=len(scan['ranges'])==360 and scan['frontOnly']
        raw,res=s.getVisionSensorImg(s.getObject('/AGV/base_link/LidarScanDisplay'))
        pixels=bytes(raw);cyan=sum(pixels[i]<40 and pixels[i+1]>200 and pixels[i+2]>100 for i in range(0,len(pixels),3));tests['visible_lidar_plot']=cyan>0
        Image.frombytes('RGB',tuple(res),pixels).transpose(Image.Transpose.FLIP_TOP_BOTTOM).resize((512,512)).save(here/'reports/lidar_returns.png')
        for name in ('front','rear'):
            raw,res=s.getVisionSensorImg(s.getObject('/AGV/base_link/camera_'+name));tests[name+'_resolution']=res==[640,360]
            Image.frombytes('RGB',tuple(res),bytes(raw)).transpose(Image.Transpose.FLIP_TOP_BOTTOM).save(here/('reports/'+name+'_camera.png'))
        rate=lambda stamps:(len(stamps)-1)/(max(stamps)-min(stamps))
        rates=dict(wheel_feedback_hz=rate(feedback_times),imu_hz=rate(imu_times),scan_hz=rate(scan_times),qa_camera_hz=rate(image_times))
        tests['feedback_25hz']=abs(rates['wheel_feedback_hz']-25)<.1
        tests['imu_25hz']=abs(rates['imu_hz']-25)<.1
        tests['scan_10hz']=abs(rates['scan_hz']-10)<.1
        tests['qa_camera_5hz']=abs(rates['qa_camera_hz']-5)<.1
        result=dict(tests=tests,passed=all(tests.values()),straight_displacement_m=distance,maximum_body_tilt_rad=max(tilt),rates=rates,ros_lyrical_runtime_tested=False,mppi_tested=False,lock_angle_measured=True,steering_speed_measured=cfg['plant']['steering_speed_measured'],steering_center_to_lock_s=cfg['plant']['steering_center_to_lock_s'])
        (here/'reports/native_smoke.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));assert result['passed']
    finally:
        s.stopSimulation();s.setStepping(False)
        for _ in range(100):
            if s.getSimulationState()==s.simulation_stopped:break
            time.sleep(.02)


if __name__=='__main__':main()
