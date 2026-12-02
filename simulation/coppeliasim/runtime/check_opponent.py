"""Native script/geometry parity and explicit-referee reset check, no ROS."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'ros2_ws/src/robot_navigation'))
from robot_navigation.simulation_fixtures import oracle_track


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=23010);p.add_argument('--output',required=True);a=p.parse_args()
    sim=RemoteAPIClient(port=a.port).require('sim');scene=ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'
    if sim.getSimulationState()!=sim.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    cfg=dict(id='parity',spawn_at_s=.1,move_at_s=.2,speed_mps=.5,points=[[2.,2.],[2.1,2.],[2.1,2.1]],parked_yaw=-.4,length_m=.4,width_m=.25,height_m=.3)
    rows=[]
    try:
        sim.loadScene(str(scene));body=sim.getObject('/AGV')
        sim.writeCustomDataBlock(body,'SENSOR_OPTIONS',sim.packTable(dict(images=False,visualize=False)))
        opponent=sim.createPrimitiveShape(sim.primitiveshape_cuboid,[.4,.25,.3],0);sim.setObjectAlias(opponent,'ScriptedOpponent')
        sim.setObjectPosition(opponent,-1,[2.,2.,-2.]);sim.setObjectInt32Param(opponent,sim.shapeintparam_static,1)
        sim.writeCustomDataBlock(opponent,'SIM_SCENARIO',sim.packTable(cfg))
        script=sim.createScript(sim.scripttype_simulation,(ROOT/'simulation/coppeliasim/lua/opponent.lua').read_text(),0,'lua');sim.setObjectParent(script,opponent,True)
        sim.setStepping(True);sim.startSimulation();sim.step()
        state=sim.unpackTable(sim.readCustomDataBlock(opponent,'SIM_OPPONENT_STATE'))
        rows.append(dict(name='no explicit start stays hidden',passed=not state['active'] and sim.getObjectPosition(opponent,-1)[2]<-1))
        start=sim.getSimulationTime();sim.writeCustomDataBlock(body,'SIM_REFEREE',sim.packTable(dict(active=True,start_s=start)))
        for i in range(40):
            sim.step();state=sim.unpackTable(sim.readCustomDataBlock(opponent,'SIM_OPPONENT_STATE'));expected=oracle_track(state['time']-start,cfg)
            passed=state['active']==(expected is not None)
            if expected:
                passed &= all(abs(state[key]-value)<1e-8 for key,value in [('x',expected.x),('y',expected.y),('vx',expected.vx),('vy',expected.vy),('yaw',expected.yaw)])
                position=sim.getObjectPosition(opponent,-1);passed &= math.dist(position[:2],expected.xy)<1e-8
            rows.append(dict(name='trajectory '+str(i),passed=passed,state=state))
        start=sim.getSimulationTime();sim.writeCustomDataBlock(body,'SIM_REFEREE',sim.packTable(dict(active=True,start_s=start)))
        for _ in range(16):sim.step()
        stop=sim.getSimulationTime();sim.writeCustomDataBlock(body,'SIM_REFEREE',sim.packTable(dict(active=True,start_s=start,stop_s=stop)))
        expected=oracle_track(stop-start,cfg)
        for i in range(10):
            sim.step();state=sim.unpackTable(sim.readCustomDataBlock(opponent,'SIM_OPPONENT_STATE'))
            rows.append(dict(name='round end freezes in place '+str(i),passed=state['active'] and math.dist((state['x'],state['y']),expected.xy)<1e-8 and state['vx']==0 and state['vy']==0))
        sim.writeCustomDataBlock(body,'SIM_REFEREE',sim.packTable(dict(active=False)));sim.step()
        state=sim.unpackTable(sim.readCustomDataBlock(opponent,'SIM_OPPONENT_STATE'))
        rows.append(dict(name='reset hides opponent',passed=not state['active'] and sim.getObjectPosition(opponent,-1)[2]<-1))
    finally:
        if sim.getSimulationState()!=sim.simulation_stopped:sim.stopSimulation();sim.setStepping(False)
        while sim.getSimulationState()!=sim.simulation_stopped:time.sleep(.01)
        sim.loadScene(str(scene))
    result=dict(passed=all(row['passed'] for row in rows),checks=rows)
    Path(a.output).write_text(json.dumps(result,indent=2));print(json.dumps(dict(passed=result['passed'],checks=len(rows))))
    if not result['passed']:raise SystemExit(1)


if __name__=='__main__':main()
