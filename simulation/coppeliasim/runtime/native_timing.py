"""Separate native rendering cost from ROS/ZMQ streaming overhead."""
import argparse
import json
from pathlib import Path
import time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args()
    client=RemoteAPIClient(port=23010);s=client.require('sim')
    assert s.getSimulationState()==s.simulation_stopped
    body=s.getObject('/AGV');script=s.getObject('/AGV/LyricalSensors');rows=[]
    for hz,stream in ((5,False),(30,False),(30,True)):
        s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(cameraHz=hz,images=True,bridgeStreaming=stream,visualize=False)))
        s.setStepping(True);s.startSimulation();s.setThreadSwitchTiming(.0001);begin=time.monotonic()
        dt=s.getFloatParam(s.floatparam_simulation_time_step)
        for i in range(round(2/dt)):
            s.step()
            if stream:s.callScriptFunction('bridgeExchange',script)
        elapsed=time.monotonic()-begin
        rows.append(dict(camera_hz=hz,streaming=stream,wall_s=elapsed,real_time_factor=s.getSimulationTime()/elapsed))
        s.stopSimulation();s.setStepping(False)
        while s.getSimulationState()!=s.simulation_stopped:time.sleep(.01)
    Path(a.output).write_text(json.dumps(rows,indent=2));print(json.dumps(rows,indent=2))


if __name__=='__main__':main()
