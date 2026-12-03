"""Clone the calibrated robot into a separate parameterized race scene.

Course length/grade are required scenario inputs. No source robot measurements,
meshes, URDF or saved Events 3/4 scene are changed.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/robot_navigation'))
from robot_navigation.race_geometry import course_spec,course_point


def main():
    p=argparse.ArgumentParser();p.add_argument('--length-m',type=float,required=True);p.add_argument('--grade-deg',type=float,required=True)
    p.add_argument('--lanes',type=int,default=3);p.add_argument('--margin-m',type=float,default=3.);p.add_argument('--tape-width-m',type=float,default=.05)
    p.add_argument('--tile-seams', action='store_true',
                   help='Render faint longitudinal tile seams and keep the cross-course tapes black')
    p.add_argument('--port',type=int,default=23010);p.add_argument('--output',required=True);p.add_argument('--report',required=True)
    a=p.parse_args();course=course_spec(a.length_m,a.grade_deg,lanes=a.lanes,margin_m=a.margin_m,tape_width_m=a.tape_width_m)
    if a.tile_seams:
        course['longitudinal_marking'] = 'faint 0.05 m seam'
    s=RemoteAPIClient(port=a.port).require('sim')
    if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    original=ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt';output=Path(a.output).resolve()
    if output==original.resolve():raise ValueError('Race output must be a separate scene')
    s.loadScene(str(original))
    body=s.getObject('/AGV');base=s.getObject('/AGV/base_link');relative=s.getObjectMatrix(body,base)
    for h in s.getObjectsInTree(s.handle_scene,s.sceneobject_shape,0):
        alias=s.getObjectAlias(h)
        if alias=='FlatGrass' or alias.startswith(('UPost','RopeMarking')):s.removeObjects([h])
    angle=math.radians(a.grade_deg)
    def cube(name,size,location,color,respondable=False):
        h=s.createPrimitiveShape(s.primitiveshape_cuboid,size,0);s.setObjectAlias(h,name)
        s.setObjectPosition(h,-1,course_point(course,*location));s.setObjectOrientation(h,-1,[0.,-angle,0.])
        s.setObjectInt32Param(h,s.shapeintparam_static,1);s.setObjectInt32Param(h,s.shapeintparam_respondable,int(respondable))
        s.setShapeColor(h,None,s.colorcomponent_ambient_diffuse,color)
        if respondable:
            s.setFloatProperty(h,'newton.staticFriction',1.2);s.setFloatProperty(h,'newton.kineticFriction',1.)
        return h
    total=a.length_m+2*a.margin_m;width=a.lanes*course['lane_width_m']
    cube('RaceRoad',[total,width,.1],[a.length_m/2,0.,-.05],[.64,.64,.62],True)
    tile=course['lane_width_m']
    for j in range(a.lanes):
        y=(j-(a.lanes-1)/2)*tile
        for i in range(math.ceil(total/tile)):
            lo=-a.margin_m+i*tile;length=min(tile,course['maximum_s']-lo)
            color=.61+.025*((i+j)%2)
            cube(f'RaceTile_{j}_{i}',[length-.002,tile-.002,.001],[lo+length/2,y,.0006],[color,color,color-.015])
    for j in range(a.lanes+1):
        y=(j-a.lanes/2)*tile
        colour, seam_width = ([.56,.56,.545],.05) if a.tile_seams else ([.015,.015,.015],a.tape_width_m)
        cube('RaceLaneLine'+str(j),[total,seam_width,.0008],[a.length_m/2,y,.0015],colour)
    for name,distance in (('Start',0.),('Turn',a.length_m)):
        cube('Race'+name+'Tape',[a.tape_width_m,width,.0008],[distance,0.,.0017],[.005,.005,.005])
    cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'));cfg['race']=course
    cfg['simulationOnly']['groundAliases']=['RaceRoad']
    s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(cfg))
    for name,file in (('LyricalBase','base.lua'),('LyricalSensors','sensors.lua')):
        s.setScriptStringParam(s.getObject('/AGV/'+name),s.scriptstringparam_text,(ROOT/'simulation/coppeliasim/lua'/file).read_text())
    edge=cfg['geometry']['wheelbase_m']/2+cfg['geometry']['wheel_radius_m']
    course['start_base_s']=-edge-.02
    matrix=s.buildMatrix(course_point(course,course['start_base_s'],0.),[0.,-angle,0.])
    s.setObjectMatrix(body,-1,s.multiplyMatrices(matrix,relative))
    # Include the final start pose in the serialized scenario metadata.
    cfg['race']=course;s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(cfg))
    output.parent.mkdir(parents=True,exist_ok=True);s.saveScene(str(output))
    report=dict(course=course,scene_sha256=hashlib.sha256(output.read_bytes()).hexdigest(),
                source_events_scene_sha256=hashlib.sha256(original.read_bytes()).hexdigest(),
                geometry_sha256=cfg['source_geometry_sha256'],steering_center_to_lock_s=cfg['geometry']['steering_center_to_lock_s'],
                note='Scenario length/grade/tape width are configured QA values, not measured course facts; tire/plant/camera geometry retained')
    report_path=Path(a.report);report_path.parent.mkdir(parents=True,exist_ok=True)
    report_path.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))


if __name__=='__main__':main()
