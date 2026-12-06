"""Hunter benchmark: Hunter win rate against the real Evader over LiDAR range x number of cinder blocks.

The Hunter counterpart of scorecard.py. Each variant is a search pattern, optionally followed by Hunter attribute
overrides after '@'. Same seeds for every variant, so differences are paired.

    python simulation/match2d/hunter_bench.py --seeds 40 default ring
    python simulation/match2d/hunter_bench.py --seeds 40 "spiral:dr=2.5:per_turn=4" "default@memory_s=0"

Variants:
    default                    hunter.py as event_node.py runs it (outward spiral + target memory)
    shadow                     search where our LiDAR has not looked yet (search_map.py)
    ring                       the earlier fixed ring (+-5, +-5)
    spiral:k=v:...             spiral_points() kwargs (r0, dr, per_turn, r_max, back_in)
    tour|guard|square|shuffle  match2d.hunter_search_points styles
    ...@attr=v,attr=v          set Hunter attributes after construction, e.g. @memory_s=0,goal_hold_s=1
The Hunter sees cinder blocks as grey_block tracks (as the real tracker will report them).
"""
import argparse
import collections
import itertools
import multiprocessing as mp
import random
import time

import match2d
from match2d import Match, MatchConfig
from robot_navigation import hunter as H

LIDARS = (6., 10.)
BLOCKS = (1, 3, 5)


def hunter_kwargs(base):
    if base == 'default':
        return {}
    if base == 'shadow':
        return {'search': 'shadow'}
    if base == 'ring':
        return {'search_points': H.SEARCH_RING}
    if base.startswith('spiral'):
        return {'spiral': {k: float(v) for k, v in (p.split('=') for p in base.split(':')[1:])}}
    return {'search_points': match2d.hunter_search_points(base, random.Random(0))}


def one(job):
    seed, name, lidar, blocks, noise, hspeed, opponent, sensing = job
    base, _, attrs = name.partition('@')
    kw = hunter_kwargs(base)
    sets = {k: float(v) for k, v in (p.split('=') for p in attrs.split(',') if p)}

    def factory(car):
        h = H.Hunter(**kw, length=car.length, width=car.width)
        for k, v in sets.items():
            setattr(h, k, v)
        return h

    cfg = MatchConfig(seed=seed, lidar_range=lidar, n_blocks=blocks, hunter_sees_blocks=True, track_noise=noise,
                      evader_model=opponent, sensing=sensing)
    cfg.hunter.max_speed = hspeed
    m = Match(cfg, hunter_factory=factory)
    result = m.run()
    return name, lidar, blocks, result, m.discovered


def hunter_won(result):
    return result.startswith('hunter_wins') or result == 'evader_out_of_bounds'


def report(names, rows, seeds):
    for n in names:
        rs = [r for r in rows if r[0] == n]
        found = sorted(r[4] for r in rs if r[4] is not None)
        cells = '  '.join(f'L{li:g}/B{bl}:{100 * sum(hunter_won(r[3]) for r in rs if r[1] == li and r[2] == bl) / seeds:3.0f}'
                          for li, bl in itertools.product(LIDARS, BLOCKS))
        print(f'{n:34s} Hunter {100 * sum(hunter_won(r[3]) for r in rs) / len(rs):5.1f} %  '
              f'discovered {len(found)}/{len(rs)} median {found[len(found) // 2] if found else -1:5.1f} s  | {cells}')
        print('    ' + ', '.join(f'{k} {v}' for k, v in collections.Counter(r[3] for r in rs).most_common()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('variants', nargs='+')
    ap.add_argument('--seeds', type=int, default=20, help='seeds per cell (6 cells per variant)')
    ap.add_argument('--first-seed', type=int, default=5000)
    ap.add_argument('--noise', type=float, default=MatchConfig.track_noise, help='tracker position noise, m (1 sigma)')
    ap.add_argument('--hunter-speed', type=float, default=1.2, help='Hunter top speed, m/s (Evader stays 1.2)')
    ap.add_argument('--opponent', default='ours', choices=('ours', 'diff', 'diff_post'), help='Evader model (match2d)')
    ap.add_argument('--sensing', default='scan', choices=('scan', 'points'), help="'points' = the old optimistic sensing")
    a = ap.parse_args()
    jobs = [(s, n, li, bl, a.noise, a.hunter_speed, a.opponent, a.sensing) for n in a.variants for li, bl in itertools.product(LIDARS, BLOCKS)
            for s in range(a.first_seed, a.first_seed + a.seeds)]
    t0 = time.time()
    with mp.Pool() as pool:
        rows = pool.map(one, jobs, chunksize=4)
    report(a.variants, rows, a.seeds)
    print(f'{time.time() - t0:.0f} s wall, {len(rows)} matches')


if __name__ == '__main__':
    main()
