"""Verify the local pacer refuses expired and mismatched start requests."""
import argparse
import json
from pathlib import Path
import time
import uuid
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args()
    client=RemoteAPIClient(port=23010);s=client.require('sim');body=s.getObject('/AGV')
    assert s.getSimulationState()==s.simulation_stopped
    def read(key):
        raw=s.readCustomDataBlock(body,key)
        return s.unpackTable(raw) if raw else {}
    geometry=read('LYRICAL_CONFIG')['source_geometry_sha256'];rows=[]
    try:
        stale=dict(run_id=uuid.uuid4().hex,action='start',wall_created_s=time.time()-30,geometry_sha256=geometry)
        s.writeCustomDataBlock(body,'NATIVE_PACER_REQUEST',s.packTable(stale));time.sleep(.3)
        rows.append(dict(check='expired start ignored',passed=s.getSimulationState()==s.simulation_stopped and read('NATIVE_PACER_STATUS').get('run_id')!=stale['run_id']))
        wrong=dict(run_id=uuid.uuid4().hex,action='start',wall_created_s=time.time(),geometry_sha256='wrong')
        s.writeCustomDataBlock(body,'NATIVE_PACER_REQUEST',s.packTable(wrong));deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            status=read('NATIVE_PACER_STATUS')
            if status.get('run_id')==wrong['run_id']:break
            time.sleep(.02)
        rows.append(dict(check='geometry mismatch rejected',passed=s.getSimulationState()==s.simulation_stopped and status.get('run_id')==wrong['run_id'] and status.get('state')=='error'))
    finally:s.writeCustomDataBlock(body,'NATIVE_PACER_REQUEST',s.packTable(dict(action='stop')))
    result=dict(passed=all(r['passed'] for r in rows),checks=rows)
    Path(a.output).write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    assert result['passed']


if __name__=='__main__':main()
