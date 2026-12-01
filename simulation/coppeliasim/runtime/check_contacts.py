"""Positive/negative native checks for the latched collision counter."""
import argparse
import json
from pathlib import Path
import time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args()
    client=RemoteAPIClient(port=23010);s=client.require('sim')
    scene=Path(__file__).resolve().parents[1]/'scenes/AGV_Events34_Lyrical.ttt'
    assert s.getSimulationState()==s.simulation_stopped
    rows=[]
    try:
        for overlap in (False,True):
            s.loadScene(str(scene));body=s.getObject('/AGV');script=s.getObject('/AGV/LyricalSensors')
            s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(images=False,bridgeStreaming=True,visualize=False)))
            if overlap:
                box=s.createPrimitiveShape(s.primitiveshape_cuboid,[.2,.3,.3],0)
                s.setObjectPosition(box,-1,[.16,0,.12]);s.setObjectInt32Param(box,s.shapeintparam_static,1);s.setObjectInt32Param(box,s.shapeintparam_respondable,1)
            s.setStepping(True);s.startSimulation();s.step()
            first=s.callScriptFunction('bridgeExchange',script)['collision_steps']
            for _ in range(5):s.step()
            last=s.callScriptFunction('bridgeExchange',script)['collision_steps']
            rows.append(dict(overlap=overlap,first=first,last=last,passed=(first>0 and last>=first) if overlap else last==0))
            s.stopSimulation();s.setStepping(False)
            while s.getSimulationState()!=s.simulation_stopped:time.sleep(.01)
    finally:
        if s.getSimulationState()!=s.simulation_stopped:s.stopSimulation();s.setStepping(False)
        while s.getSimulationState()!=s.simulation_stopped:time.sleep(.01)
        s.loadScene(str(scene))
    result=dict(passed=all(r['passed'] for r in rows),checks=rows)
    Path(a.output).write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    assert result['passed']


if __name__=='__main__':main()
