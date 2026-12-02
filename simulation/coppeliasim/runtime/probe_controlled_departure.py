"""Native physical reverse/quarter/pull/align/stop probe from dock fixtures.

Actual Python strategy core and source/J6 plant; no ROS, tags or trade claim.
Traces stay in the explicit output directory; summary can be committed.
"""
import argparse
import hashlib
from itertools import product
import json
import math
from pathlib import Path
import sys
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient
ROOT=Path(__file__).resolve().parents[3]
for package in ('robot_navigation','robot_description'):sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from robot_navigation.calibration import profile
from robot_navigation.events import TradingPost,Observation,wrap
from robot_navigation.parameters import render
from robot_navigation.trader_departure import departure_policy


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--port',type=int,default=23010);a=p.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    s=RemoteAPIClient(port=a.port).require('sim');scene=ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'
    if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    g=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text());cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
    params=render((ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text(),g,cad)
    footprint=json.loads(params['local_costmap']['local_costmap']['ros__parameters']['footprint']);size=(2*max(abs(x) for x,y in footprint),2*max(abs(y) for x,y in footprint))
    posts=json.loads((ROOT/'ros2_ws/src/robot_navigation/config/event_posts.json').read_text());policy=departure_policy(g,size,posts);rows=[]
    def stop():
        if s.getSimulationState()!=s.simulation_stopped:s.stopSimulation();s.setStepping(False)
        while s.getSimulationState()!=s.simulation_stopped:time.sleep(.01)
    def pose_state(state):
        q=state['pose'][3:];yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
        v=state['worldVelocity'];return (*state['pose'][:2],yaw),v[0]*math.cos(yaw)+v[1]*math.sin(yaw),state['worldAngularVelocity'][2]
    try:
        for drift,yaw_error,destination in product((-31.,31.),(-.12,.12),(1,2,None)):
            name=f'drift{drift}_yaw{yaw_error}_next{destination}'
            s.loadScene(str(scene));body=s.getObject('/AGV');base=s.getObject('/AGV/base_link');sensor=s.getObject('/AGV/LyricalSensors')
            cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'));cfg['plant']=profile(g,'grass',drift_deg_per_5m=drift)
            s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(cfg));s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(images=False,visualize=False)))
            post=posts[0];nx,ny=post['outward'];ox,oy=post['opening'];relative=s.getObjectMatrix(body,base)
            centre=(size[0]/2+.03)*math.cos(yaw_error)-post['pocket_depth_m']
            matrix=s.buildMatrix([ox+nx*centre,oy+ny*centre,0.],[0.,0.,post['yaw']+yaw_error])
            s.setObjectMatrix(body,-1,s.multiplyMatrices(matrix,relative));s.setStepping(True);s.startSimulation();dt=s.getSimulationTimeStep()
            for _ in range(round(.4/dt)):s.step()
            state=s.unpackTable(s.readCustomDataBlock(body,'SIM_STATE'));initial,v,w=pose_state(state)
            core=TradingPost(initial,posts,g['wheelbase_m'],g['track_width_m'],departure_policy=policy)
            core.order=[post['id']]+([posts[destination]['id']] if destination is not None else []);core.state='UNDOCK';core.undock_start=initial;core.visited.add(post['id'])
            trail=[];states=[];reverse=0.;previous=initial;last=-1.;done=False;contacts=0
            while s.getSimulationTime()<42.:
                state=s.unpackTable(s.readCustomDataBlock(body,'SIM_STATE'));pose,v,w=pose_state(state)
                if state['time']!=last:
                    last=state['time'];dx,dy=pose[0]-previous[0],pose[1]-previous[1];mid=previous[2]+wrap(pose[2]-previous[2])/2
                    if dx*math.cos(mid)+dy*math.sin(mid)<-1e-5:reverse+=math.hypot(dx,dy)
                    previous=pose
                    decision=core.tick(Observation(last,pose,linear_speed_mps=v,angular_speed_rps=w))
                    if not states or states[-1]['state']!=decision.state:states.append(dict(t=last,state=decision.state,pose=pose))
                    trail.append(dict(t=last,pose=pose,v=v,w=w,state=decision.state))
                    vx,wz=decision.velocity or (0.,0.)
                    s.writeCustomDataBlock(body,'TWIST_COMMAND',s.packTable(dict(time=s.getSimulationTime(),vx=vx,vy=0.,wz=wz,steer_mode='4ws')))
                    batch=s.callScriptFunction('bridgeExchange',sensor);contacts=batch['collision_steps']
                    if contacts or decision.state=='DEPART_COMPLETE':done=decision.state=='DEPART_COMPLETE';break
                s.step()
            target=core.departure_destination;heading=abs(wrap(math.atan2(target[1]-pose[1],target[0]-pose[0])-pose[2])) if target else math.inf
            checks=dict(complete=done,zero_contacts=contacts==0,reverse_bound=reverse<=policy['reverse_limit_m'],
                clear=math.hypot(pose[0]-ox,pose[1]-oy)>=policy['handoff_clearance_m'],aligned=heading<=policy['handoff_audit_heading_rad'],
                stopped=abs(v)<.03 and abs(w)<.05,source_j6=cfg['plant']['steering_center_to_lock_s']==.21)
            row=dict(case=name,drift_deg_per_5m=drift,dock_yaw_error_rad=yaw_error,next_post=destination,success=all(checks.values()),checks=checks,
                reverse_m=reverse,final_pose=pose,final_heading_error_rad=heading,collision_steps=contacts,states=states)
            (out/(name+'.json')).write_text(json.dumps(trail));rows.append(row)
            result=dict(success=all(r['success'] for r in rows),completed=len(rows),required=12,policy=policy,cases=rows,
                source_sha256={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in ['ros2_ws/src/robot_navigation/robot_navigation/events.py','ros2_ws/src/robot_navigation/robot_navigation/trader_departure.py']},
                scope='Actual native reverse/turn/pull/align/stop from dock fixture. Not an accepted trade/tag/ROS integration test; no calibrated sensor noise.')
            (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:row[k] for k in ('case','success','checks','reverse_m')}),flush=True)
            stop()
    finally:stop();s.loadScene(str(scene))
    if not result['success']:raise SystemExit(1)


if __name__=='__main__':main()
