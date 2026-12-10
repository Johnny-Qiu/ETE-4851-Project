"""Sequential complete matches, checkpoint each outcome including losses."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

from robot_navigation.match_benchmark import scenarios,aggregate

ROOT=Path(__file__).resolve().parents[3]


def main():
    p=argparse.ArgumentParser();p.add_argument('--sim-host',required=True);p.add_argument('--output',required=True)
    p.add_argument('--n',type=int,default=2);p.add_argument('--seed',type=int,default=20261201)
    p.add_argument('--roles',nargs='+',choices=['evader','hunter','trader'],default=['evader','hunter','trader'])
    p.add_argument('--controller',choices=['mppi','simple'],default='mppi',help='simple = the real car goal_follower (Friday stack, incl. Trader prestage 0.8)')
    p.add_argument('--no-drive-model',action='store_true',help='Trader: sim base honours any speed (old clock, no 15 %% throttle floor)');a=p.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    templates={role:json.loads(Path(__file__).with_name(f'event_{role}.json').read_text()) for role in ('evader','hunter','trader')}
    values=[s for s in scenarios(templates,a.n,a.seed) if s['role'] in a.roles];(out/'scenarios.json').write_text(json.dumps(values,indent=2)+'\n');results=[]
    for scenario in values:
        directory=out/scenario['name'];directory.mkdir(parents=True,exist_ok=True);source=directory/'scenario.json'
        source.write_text(json.dumps(scenario,indent=2)+'\n')
        if not (directory/'result.json').exists():
            with (directory/'match.log').open('w') as log:
                subprocess.run([sys.executable,str(Path(__file__).with_name('event_match.py')),'--sim-host',a.sim_host,
                    '--scenario',str(source),'--output',str(directory),'--tuning-file',str(ROOT/'ros2_ws/src/robot_navigation/config/mppi_tuned.json'),'--controller',a.controller,*(['--no-drive-model'] if a.no_drive_model else [])],stdout=log,stderr=subprocess.STDOUT,check=False)
        result=json.loads((directory/'result.json').read_text());results.append(result)
        summary=aggregate(results,a.n,tuple(dict.fromkeys(a.roles)));summary['seed']=a.seed
        summary['full_results']=results
        (out/'result.json').write_text(json.dumps(summary,indent=2)+'\n')
        print(json.dumps(summary['runs'][-1]),flush=True)
    if not summary['complete']:raise SystemExit(1)


if __name__=='__main__':main()
