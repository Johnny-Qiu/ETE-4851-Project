"""Sequential fixed-scenario race regression; each result is checkpointed."""
import argparse
import json
from pathlib import Path
import subprocess
import sys


def main():
    p=argparse.ArgumentParser();p.add_argument('--sim-host',required=True);p.add_argument('--scene',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    cases=[('quarter',['--speed-fraction','.25']),('half',['--speed-fraction','.5']),('three_quarter',['--speed-fraction','.75']),
           ('full_centre',[]),('full_left',['--offset','.25','--yaw-deg','8','--drift','31']),
           ('full_right',['--offset','-.25','--yaw-deg','-8','--drift','-31']),('lane_dropout',['--drop-lane'])]
    results=[]
    for name,options in cases:
        directory=out/name
        if not (directory/'result.json').exists():
            subprocess.run([sys.executable,str(Path(__file__).with_name('race_match.py')),'--sim-host',a.sim_host,'--scene',a.scene,'--output',str(directory),*options],check=False)
        result=json.loads((directory/'result.json').read_text());results.append(dict(case=name,**result))
        (out/'result.json').write_text(json.dumps(dict(success=all(row['success'] for row in results),completed=len(results),required=len(cases),runs=results),indent=2)+'\n')
        print(json.dumps(dict(case=name,success=result['success'],finish_time_s=result.get('finish_time_s'))),flush=True)
        if not result['success']: raise SystemExit(1)


if __name__=='__main__':main()
