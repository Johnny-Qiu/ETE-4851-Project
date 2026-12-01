"""Sequential, resumable MPPI candidate trials on the dedicated simulator."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[3]


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--sim-host',required=True);p.add_argument('--runs-dir',required=True);p.add_argument('--output',required=True)
    p.add_argument('--variants',nargs='+',default=['responsive','dense','fast'])
    p.add_argument('--surfaces',nargs='+',choices=['grass','pavement'],default=['grass','pavement'])
    p.add_argument('--cases',nargs='+',choices=['straight','reverse','offset','obstacle','dock','circle','coast'],default=['straight','reverse','offset','obstacle','dock'])
    p.add_argument('--repeat',type=int,default=1);p.add_argument('--resume',action='store_true')
    p.add_argument('--stop-on-failure',action='store_true')
    p.add_argument('--native-pacer',action='store_true')
    a=p.parse_args()
    if a.repeat<1:p.error('--repeat must be positive')
    output=Path(a.output);output.parent.mkdir(parents=True,exist_ok=True)
    result=json.loads(output.read_text()) if a.resume and output.exists() else dict(truth_localization=True,nav2_version='1.5.2',trials=[])
    runtime=Path(__file__).resolve().parent
    for variant in a.variants:
        spec=runtime/('candidate_'+variant+'.json') if variant!='baseline' else None
        if spec and not spec.is_file():p.error('Missing candidate '+str(spec))
        for surface in a.surfaces:
            for case in a.cases:
                for repeat in range(a.repeat):
                    key=f'{variant}/{surface}/{case}/{repeat}'
                    if a.resume and any(row['key']==key for row in result['trials']):continue
                    folder=Path(a.runs_dir)/key;folder.mkdir(parents=True,exist_ok=True)
                    command=[sys.executable,str(runtime/'acceptance.py'),'--sim-host',a.sim_host,'--case',case,'--surface',surface,'--output',str(folder)]
                    if spec:command+=['--tuning-file',str(spec)]
                    if a.native_pacer:command+=['--native-pacer']
                    began=time.monotonic()
                    with (folder/'harness.log').open('w') as log:
                        process=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT)
                    row=json.loads((folder/'result.json').read_text()) if (folder/'result.json').exists() else dict(success=False,error='Harness exited before writing a result; inspect harness.log')
                    row.update(key=key,variant=variant,repeat=repeat,exit_code=process.returncode,wall_duration_s=time.monotonic()-began,logs=str(folder))
                    row['candidate']=json.loads(spec.read_text()) if spec else None
                    row['scene_sha256']=hashlib.sha256((ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt').read_bytes()).hexdigest()
                    row['geometry_sha256']=hashlib.sha256((ROOT/'johnny/config/robot_geometry.json').read_bytes()).hexdigest()
                    result['trials'].append(row)
                    output.write_text(json.dumps(result,indent=2))
                    print(json.dumps({k:row.get(k) for k in ('key','success','error_distance_m','peak_speed_mps','real_time_factor','error')}),flush=True)
                    if a.stop_on_failure and not row['success']:raise SystemExit(1)
    if not all(row['success'] for row in result['trials']):raise SystemExit(1)


if __name__=='__main__':main()
