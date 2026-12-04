"""Native race-surface/visibility checks and upright camera samples, no ROS."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from PIL import Image
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/robot_navigation'))
from robot_navigation.race_geometry import course_point,course_position,lane_from_truth
from robot_navigation.bridge_math import image_bgr
from robot_description.camera_geometry import calibrate_simulator_image


def main():
    p=argparse.ArgumentParser();p.add_argument('--scene',required=True);p.add_argument('--port',type=int,default=23010);p.add_argument('--output-dir',required=True);a=p.parse_args()
    s=RemoteAPIClient(port=a.port).require('sim');scene=Path(a.scene).resolve();output=Path(a.output_dir);output.mkdir(parents=True,exist_ok=True)
    if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    checks={};observations={};stamps=[];source=ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'
    try:
        s.loadScene(str(scene));body=s.getObject('/AGV');base=s.getObject('/AGV/base_link');sensor=s.getObject('/AGV/LyricalSensors')
        cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'));course=cfg['race'];relative=s.getObjectMatrix(body,base)
        checks['lane_width_1_524m']=course['lane_width_m']==1.524
        checks['j6_021s']=cfg['geometry']['steering_center_to_lock_s']==.21
        checks['tapes_nonrespondable']=all(s.getObjectInt32Param(s.getObject('/Race'+name+'Tape'),s.shapeintparam_respondable)==0 for name in ('Start','Turn'))
        angle=math.radians(course['grade_deg'])
        matrix=s.buildMatrix(course_point(course,2.,0.),[0.,-angle,0.]);s.setObjectMatrix(body,-1,s.multiplyMatrices(matrix,relative))
        s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(images=False,visualize=False,bridgeStreaming=True,raceLaneTruth=True,cameraHz=30.)))
        s.setStepping(True);s.startSimulation();dt=s.getSimulationTimeStep();contacts=0
        for i in range(round(3./dt)):
            if i==round(2.6/dt):s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(images=True,visualize=False,bridgeStreaming=True,raceLaneTruth=True,cameraHz=30.)))
            s.step();batch=s.callScriptFunction('bridgeExchange',sensor);contacts=max(contacts,batch['collision_steps'])
            for frame in batch['frames']:
                if frame.get('race_truth'):
                    stamps.append(frame['time'])
                    observations={o['camera']:o for o in lane_from_truth(course,cfg['cameraModels'],frame['race_truth'],frame['time'])}
        position=s.getObjectPosition(base,-1);orientation=s.getObjectOrientation(base,-1)
        checks['surface_height_stable']=abs(sum((position[i]-course['origin'][i])*course['normal'][i] for i in range(3)))<.015
        checks['rest_does_not_slide_5cm']=abs(course_position(course,position)-2.)<.05
        checks['aligned_to_grade']=abs(orientation[1]+angle)<.02
        checks['road_excluded_from_contacts']=contacts==0
        hz=(len(stamps)-1)/(stamps[-1]-stamps[0]);checks['lane_truth_30hz']=abs(hz-30.)<.8
        for name in ('front','rear'):
            observation=observations[name]
            checks[name+'_lane_visible']=observation['confidence']==1.
            checks[name+'_tape_visible']=observation['tape_distance_m'] is not None
            checks[name+'_centred']=abs(observation['lateral_offset_m'])<.02 and abs(observation['heading_err_rad'])<.02
            raw,res=s.getVisionSensorImg(s.getObject('/AGV/base_link/camera_'+name))
            image=Image.frombytes('RGB',tuple(res),image_bgr(raw,*res),'raw','BGR')
            calibrate_simulator_image(image,cfg['cameraModels'][name]).save(output/('race_'+name+'.png'))
        report=dict(passed=all(checks.values()),checks=checks,course=course,lane_truth_hz=hz,lane_truth=observations,
                    actual_base_position=position,actual_base_orientation=orientation,collision_steps=contacts,
                    scope='Native 6 m/5 degree or explicitly supplied QA scenario, not measured field grade or full ROS/race validation')
        (output/'race_course_native.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
        if not report['passed']:raise SystemExit(1)
    finally:
        if s.getSimulationState()!=s.simulation_stopped:s.stopSimulation();s.setStepping(False)
        while s.getSimulationState()!=s.simulation_stopped:time.sleep(.01)
        s.loadScene(str(source))


if __name__=='__main__':main()
