"""Summarise Trader approach legs from exported bundles (roadmap S1 step 1).

For each bundle (reports/event4/trader_legs/<name>/ from export_trader_leg.py) prints, from the route start to the
first capture: a time table of pose, distance to staging, heading error to the staging yaw, measured speed,
MPPI vx and plan changes; then where every reverse command run starts. Prints summaries only, never the trace.

    python simulation/coppeliasim/runtime/trader_leg_analysis.py simulation/coppeliasim/reports/event4/trader_legs/*
"""
import argparse
import gzip
import json
import math
from pathlib import Path

REVERSE_VX=-.03  # same threshold as replay_trader_leg.reverse_command_runs


def load(directory):
    result=json.loads((directory/'result.json').read_text())
    plain=directory/'trace.json'
    if plain.exists():
        return result,json.loads(plain.read_text())
    with gzip.open(directory/'trace.json.gz','rt') as handle:
        return result,json.load(handle)


def leg_window(result,target):
    trades=[b for b in result['referee']['beeps'] if b.get('completed') and b.get('valid')]
    index=next(i for i,b in enumerate(trades) if b['post']==target)
    after=trades[index-1]['elapsed_s'] if index else 0.
    states=[s for s in result['transitions'] if after<s['elapsed_s']<trades[index]['elapsed_s']]
    begin=next(s['elapsed_s'] for s in states if s['state']=='GO_TO_POST')
    capture=next(s['elapsed_s'] for s in states if s['elapsed_s']>begin and s['state'] in ('STAGE_STOP','DOCK'))
    return begin,capture


def analyse(directory,posts,step):
    result,trace=load(directory)
    epoch=result['referee']['referee_start_s']
    target=next((p['id'] for p in posts if directory.name.endswith(p['id'])),None)
    if target is None:
        raise ValueError(f'{directory.name}: name must end with the post id')
    sx,sy,syaw=next(p['staging'] for p in posts if p['id']==target)
    begin,capture=leg_window(result,target)
    inside=lambda t:begin<=t-epoch<=capture
    samples=[s for s in trace['samples'] if inside(s['t'])]
    commands=[c for c in trace['nav_commands'] if inside(c['t'])]
    plans=[p['t']-epoch for p in trace['plans'] if inside(p['t']) and p['poses']]

    def state(s):
        d=math.hypot(s['x']-sx,s['y']-sy);e=math.remainder(s['yaw']-syaw,2*math.pi)
        return d,e

    def vx_at(t):
        before=[c['vx'] for c in commands if c['t']<=t]
        return before[-1] if before else float('nan')

    def nearest_sample(t):
        return min(samples,key=lambda s:abs(s['t']-t))

    ok=result.get('timing_passed') and result.get('delivery_passed')
    print(f'\n== {directory.name}  target {target}  match passed={result["success"]}  valid run={bool(ok)} '
          f'RTF={result.get("real_time_factor")}')
    print(f'route start {begin:.1f} s, first capture {capture:.1f} s ({capture-begin:.1f} s), '
          f'{len(plans)} plans, {len(commands)} MPPI commands')
    print(f'{"t_s":>6} {"x":>7} {"y":>7} {"dist_m":>6} {"head_err":>8} {"v":>5} {"mppi_vx":>7} {"plans":>5}')
    mark=begin
    for s in samples:
        t=s['t']-epoch
        if t<mark:
            continue
        d,e=state(s)
        if d>6 and t+step<capture:  # far legs: coarser rows until within 6 m of staging
            mark=t+4*step
        else:
            mark=t+step
        print(f'{t:6.1f} {s["x"]:7.2f} {s["y"]:7.2f} {d:6.2f} {e:8.2f} {s["v"]:5.2f} {vx_at(s["t"]):7.2f} '
              f'{sum(p<=t for p in plans):5d}')
    runs=[]
    for i,c in enumerate(commands):
        if c['vx']<REVERSE_VX and (i==0 or commands[i-1]['vx']>=REVERSE_VX):
            end=next((j for j in range(i,len(commands)) if commands[j]['vx']>=REVERSE_VX),len(commands))
            runs.append((c,commands[end-1]['t']-c['t'],min(x['vx'] for x in commands[i:end])))
    print(f'reverse command runs: {len(runs)}')
    for c,length,low in runs:
        s=nearest_sample(c['t']);d,e=state(s)
        print(f'  t={c["t"]-epoch:6.1f} s  dist={d:5.2f} m  head_err={e:5.2f} rad  v={s["v"]:5.2f}  '
              f'lasts {length:4.1f} s  min vx={low:5.2f}')
    if runs:
        first=nearest_sample(runs[0][0]['t']);d,e=state(first)
        entry=next((s for s in samples if state(s)[0]<=4.),None)
        print(f'summary: first reverse {d:.2f} m from staging, heading error {e:.2f} rad; '
              + (f'entry at 4 m heading error {state(entry)[1]:.2f} rad, speed {entry["v"]:.2f} m/s' if entry else 'no 4 m entry'))
    return dict(bundle=directory.name,reverse_runs=len(runs),capture_s=capture-begin)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bundles',type=Path,nargs='+')
    parser.add_argument('--step',type=float,default=1.,help='table row spacing in seconds near staging')
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[3]
    posts=json.loads((root/'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())
    rows=[analyse(b,posts,args.step) for b in args.bundles if (b/'result.json').exists()]
    print('\n== overview')
    for row in rows:
        print(f'  {row["bundle"]:<36} reverse runs {row["reverse_runs"]:3d}  route->capture {row["capture_s"]:5.1f} s')
