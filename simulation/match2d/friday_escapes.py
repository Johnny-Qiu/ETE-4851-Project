"""match2d twin of the 12 CoppeliaSim Friday Hunter cases (planner_1208g_hunter_simple_12m, 12 m scripted Evader).

Same seed (friday_scenario hide/escape), block layout, start yaw and opponent height as the CoppeliaSim batch; Hunter
1.0 m/s (controller:=simple), 12 m LiDAR, first move at 67 s as in CoppeliaSim (--spawn-s). CoppeliaSim: 9/12, escapes seed02/17, seed02/30, seed04/30
(simulation/coppeliasim/reports/event3_friday/timelines_1208/). Variants as in hunter_bench.py.

    python simulation/match2d/friday_escapes.py default "default@guard_outward=1"
    python simulation/match2d/friday_escapes.py --jitter 20 default "default@guard_outward=1"   # +-0.1 rad start yaw x 20
    python simulation/match2d/friday_escapes.py --bench 120 --spawn-s 60 default "default@guard_outward=1"
        # laptop T2's Friday twin bench: seeds 1-120 x friday17/30, pinwheel, random start yaw (T2: 2 losses)
"""
import argparse
import functools
import multiprocessing as mp
import os
import random

import hunter_bench
from match2d import MatchConfig

# CoppeliaSim planner_1208g: our Hunter first moved at 67 s referee time (released at 60 s; ~7 s start lag).
# Workers re-import this module, so the spawn time travels in the environment.
SPAWN_S = float(os.environ.get('FRIDAY_SPAWN_S', '67'))
hunter_bench.MatchConfig = functools.partial(MatchConfig, hunter_spawn_s=SPAWN_S)

# (seed, CoppeliaSim block layout, start yaw) from planner_1208g_hunter_simple_12m.json; both heights each
CASES = [(1, 'ccw', 2.8900197584775995), (2, 'ccw', -0.41207132463796725), (3, 'cw', -0.44082806051249523),
         (4, 'cw', 0.9943926917406509), (5, 'ccw', 0.2627888097600706), (6, 'cw', 0.8161778925562109)]
COPPELIA_ESCAPES = {(2, 'friday17'), (2, 'friday30'), (4, 'friday30')}


def jobs(variants, jitter):
    rng = random.Random(0)
    out = []
    for name in variants:
        for seed, layout, yaw in CASES:
            for opp in ('friday17', 'friday30'):
                yaws = [yaw] + [yaw + rng.uniform(-.1, .1) for _ in range(jitter)]
                for y in yaws:
                    out.append((seed, name, 12., 4, MatchConfig.track_noise, 1.0, opp, 'scan', layout, y))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('variants', nargs='+')
    ap.add_argument('--jitter', type=int, default=0, help='extra runs per case with the start yaw +-0.1 rad')
    ap.add_argument('--bench', type=int, default=0, help='instead of the 12 cases: seeds 1..N, pinwheel, random yaw')
    ap.add_argument('--spawn-s', type=float, default=SPAWN_S, help='Hunter start, referee s (CoppeliaSim 67; match2d 60)')
    ap.add_argument('--processes', type=int, default=None, help='worker processes (light lane: <= 4)')
    a = ap.parse_args()
    os.environ['FRIDAY_SPAWN_S'] = str(a.spawn_s)
    js = jobs(a.variants, a.jitter) if not a.bench else [
        (seed, name, 12., 3, MatchConfig.track_noise, 1.0, opp, 'scan', 'pinwheel', None)
        for name in a.variants for opp in ('friday17', 'friday30') for seed in range(1, a.bench + 1)]
    with mp.Pool(a.processes) as pool:
        rows = pool.map(hunter_bench.one, js, chunksize=1)
    for name in a.variants:
        rs = [(j, r) for j, r in zip(js, rows) if r[0] == name]
        won = lambda sel: sum(hunter_bench.hunter_won(r[3]) for _, r in sel)  # noqa: E731
        esc = [(j, r) for j, r in rs if (j[0], j[6]) in COPPELIA_ESCAPES and not a.bench]
        print(f'{name:34s} all {won(rs)}/{len(rs)}   CoppeliaSim escape cases {won(esc)}/{len(esc)}')
        for j, r in rs:
            if not hunter_bench.hunter_won(r[3]) or not a.bench and (j[0], j[6]) in COPPELIA_ESCAPES and j[9] == dict(
                    (c[0], c[2]) for c in CASES)[j[0]]:
                print(f'    seed {j[0]} {j[6]} {j[8]} yaw {j[9] if j[9] is None else round(j[9], 2)}: {r[3]}  discovered {r[4]}')


if __name__ == '__main__':
    main()
