"""Native full-lock forward departure after explicit reverse-clearance offsets.

Diagnostic cases, not a proof that every possible maneuver is infeasible.
Ephemeral poses/config only; restores the saved scene and never contacts ROS.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time
from itertools import product

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROOT=Path(__file__).resolve().parents[3]
for package in ('robot_navigation','robot_description'):sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from robot_navigation.calibration import profile
from robot_navigation.parameters import render
from robot_navigation.events import wrap
from robot_description.geometry import turning_radius


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=23010);p.add_argument('--output',required=True)
    p.add_argument('--reverse-offsets',nargs='+',type=float,default=[.235,.35,.5,.65])
    p.add_argument('--drifts',nargs='+',type=float,default=[0.])
    p.add_argument('--yaw-errors',nargs='+',type=float,default=[0.])
    p.add_argument('--dock-nose-gap',type=float,default=.05)
    a=p.parse_args();s=RemoteAPIClient(port=a.port).require('sim')
    scene=ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'
    if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    geometry=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
    cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
    params=render((ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text(),geometry,cad)
    footprint=json.loads(params['local_costmap']['local_costmap']['ros__parameters']['footprint'])
    nose=max(p[0] for p in footprint);radius=turning_radius(geometry)
    post=json.loads((ROOT/'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())[0]
    dock_offset=a.dock_nose_gap+nose-post['pocket_depth_m'];rows=[]
    def stop():
        if s.getSimulationState()!=s.simulation_stopped:s.stopSimulation();s.setStepping(False)
        deadline=time.monotonic()+5
        while s.getSimulationState()!=s.simulation_stopped:
            if time.monotonic()>deadline:raise RuntimeError('Native probe did not stop')
            time.sleep(.01)
    try:
        for reverse,drift,yaw_error in product(a.reverse_offsets,a.drifts,a.yaw_errors):
            for direction in (-1,1):
                s.loadScene(str(scene));body=s.getObject('/AGV');base=s.getObject('/AGV/base_link');sensor=s.getObject('/AGV/LyricalSensors')
                cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'));cfg['plant']=profile(geometry,'grass',drift_deg_per_5m=drift)
                s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(cfg))
                s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(images=False,visualize=False)))
                xyz=s.getObjectPosition(body,-1);nx,ny=post['outward'];ox,oy=post['opening']
                heading=post['yaw']+yaw_error;k=math.radians(drift)/5;final_heading=heading-k*reverse
                centre=(a.dock_nose_gap+nose)*math.cos(yaw_error)-post['pocket_depth_m']
                dx=(math.sin(final_heading)-math.sin(heading))/k if abs(k)>1e-10 else -reverse*math.cos(heading)
                dy=-(math.cos(final_heading)-math.cos(heading))/k if abs(k)>1e-10 else -reverse*math.sin(heading)
                xyz[0]=ox+nx*centre+dx;xyz[1]=oy+ny*centre+dy
                s.setObjectPosition(body,-1,xyz);s.setObjectOrientation(body,-1,[0.,0.,final_heading])
                s.writeCustomDataBlock(body,'TWIST_COMMAND',b'');s.setStepping(True);s.startSimulation();dt=s.getSimulationTimeStep()
                for _ in range(round(.4/dt)):s.step()
                initial=s.callScriptFunction('bridgeExchange',sensor)
                if initial['collision_steps']:raise RuntimeError('Departure start pose already overlaps; invalid diagnostic')
                initial_yaw=s.getObjectOrientation(base,-1)[2];first=None;rotation=0.;trail=[]
                for i in range(round(12/dt)):
                    if i%2==0:s.writeCustomDataBlock(body,'TWIST_COMMAND',s.packTable(dict(time=s.getSimulationTime(),vx=.08,vy=0.,wz=direction*.08/radius)))
                    s.step();batch=s.callScriptFunction('bridgeExchange',sensor)
                    yaw=s.getObjectOrientation(base,-1)[2];rotation=abs(wrap(yaw-initial_yaw));position=s.getObjectPosition(base,-1)
                    trail.append(dict(time=s.getSimulationTime(),position=position,yaw=yaw,rotation_rad=rotation,collision_steps=batch['collision_steps']))
                    if batch['collision_steps']:first=trail[-1];break
                    if rotation>=math.pi/2:break
                rows.append(dict(reverse_clearance_m=reverse,drift_deg_per_5m=drift,initial_dock_yaw_error_rad=yaw_error,turn_direction=direction,clear_quarter_turn=first is None and rotation>=math.pi/2,
                                 rotation_rad=rotation,first_contact=first,trace=trail))
                print(json.dumps({k:rows[-1][k] for k in ('reverse_clearance_m','drift_deg_per_5m','initial_dock_yaw_error_rad','turn_direction','clear_quarter_turn','rotation_rad')}),flush=True)
                stop()
    finally:stop();s.loadScene(str(scene))
    clear=[offset for offset in a.reverse_offsets if all(r['clear_quarter_turn'] for r in rows if r['reverse_clearance_m']==offset)]
    result=dict(completed=True,steering_center_to_lock_s=geometry['steering_center_to_lock_s'],radius_m=radius,nose_offset_m=nose,
                dock_nose_gap_m=a.dock_nose_gap,dock_center_offset_m=dock_offset,surface='grass',drift_deg_per_5m=a.drifts,dock_yaw_errors_rad=a.yaw_errors,speed_mps=.08,
                minimum_tested_clear_reverse_m=min(clear) if clear else None,
                limitation='Only fixed-start full-lock forward quarter-turns tested; initial pose includes analytic source-drift reverse trajectory/yaw. No global infeasibility claim; no reverse travel physically executed in this diagnostic.',cases=rows)
    Path(a.output).write_text(json.dumps(result,indent=2))


if __name__=='__main__':main()
