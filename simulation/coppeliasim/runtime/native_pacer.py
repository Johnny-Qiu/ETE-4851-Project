"""Local CoppeliaSim pacing for a ROS bridge across the WSL2 boundary.

Idle until a fresh explicit request arrives in the dedicated scene. No network
listener, scene loads, hardware interfaces, or automatic restart of an old run.
"""
import argparse
import time
import signal
import threading
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=23010);a=p.parse_args()
    client=RemoteAPIClient(host='127.0.0.1',port=a.port);client.timeout=10;s=client.require('sim')
    handled=set()
    stopping=threading.Event()
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:stopping.set())
    def read(body,key):
        raw=s.readCustomDataBlock(body,key)
        return s.unpackTable(raw) if raw else {}
    def status(body,request,state,**values):
        s.writeCustomDataBlock(body,'NATIVE_PACER_STATUS',s.packTable(dict(run_id=request['run_id'],state=state,**values)))
    print('Native pacer ready; waiting for a fresh scene request',flush=True)
    while not stopping.is_set():
        try:
            if s.getSimulationState()!=s.simulation_stopped:time.sleep(.1);continue
            body=s.getObject('/AGV',dict(noError=True))
            if body<0:time.sleep(.1);continue
            request=read(body,'NATIVE_PACER_REQUEST');run=request.get('run_id')
            age=time.time()-request.get('wall_created_s',0)
            if not run or run in handled or request.get('action')!='start' or not 0<=age<10:
                time.sleep(.05);continue
            handled.add(run)
            cfg=read(body,'LYRICAL_CONFIG')
            if cfg.get('source_geometry_sha256')!=request.get('geometry_sha256'):
                status(body,request,'error',error='geometry fingerprint mismatch');continue
            print('Starting requested native-paced run '+run,flush=True)
            s.setStepping(True);s.startSimulation();s.setThreadSwitchTiming(.00001)
            dt=s.getSimulationTimeStep();sim_time=s.getSimulationTime();began=time.monotonic()-sim_time
            status(body,request,'running',simulation_step_s=dt)
            try:
                while not stopping.is_set() and s.getSimulationState()!=s.simulation_stopped:
                    remaining=sim_time-(time.monotonic()-began)
                    if remaining>0:time.sleep(min(remaining,.02));continue
                    s.step();sim_time+=dt
            finally:
                if s.getSimulationState()!=s.simulation_stopped:s.stopSimulation()
                s.setStepping(False)
            status(body,request,'stopped')
            print('Stopped native-paced run '+run,flush=True)
        except KeyboardInterrupt:break
        except Exception as exc:
            print('Native pacer error: '+str(exc),flush=True);time.sleep(.2)


if __name__=='__main__':main()
