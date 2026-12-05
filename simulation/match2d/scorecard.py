"""Evader scorecard: win rate across Hunter styles x LiDAR range x number of cinder blocks.

    python simulation/match2d/scorecard.py --seeds 20
    python simulation/match2d/scorecard.py --seeds 20 --evader hide_offset=0.65   (compare a tunable)

The Evader is scored over the whole matrix so it is not tuned to one Hunter. Rule violations count as losses.
"""
import argparse
import ast
import collections
import itertools
import multiprocessing as mp
import time

from match2d import HUNTER_STYLES, Match, MatchConfig

LIDARS = (6., 10.)
BLOCKS = (1, 3, 5)


def one(args):
    seed, style, lidar, blocks, kw, memory = args
    m = Match(MatchConfig(seed=seed, hunter_style=style, lidar_range=lidar, n_blocks=blocks, evader_kwargs=kw,
                          hunter_memory=memory))
    r = m.run()
    ev = m.evader_sm
    behind = ev.flee_margin is not None and ev.flee_margin < 0   # Hunter ahead of us on the best route when we fled
    return style, lidar, blocks, r, m.contacts > 0, behind, ev.stall_count > 0, ev.flee_margin


def scorecard(seeds, kw, first_seed=1000, processes=None, memory=False):
    jobs = [(s, st, li, bl, kw, memory) for st, li, bl in itertools.product(HUNTER_STYLES, LIDARS, BLOCKS)
            for s in range(first_seed, first_seed + seeds)]
    with mp.Pool(processes) as pool:
        return pool.map(one, jobs, chunksize=8)


def report(rows):
    win = lambda rs: 100 * sum(r[3].startswith('evader_wins') for r in rs) / max(1, len(rs))
    print(f'Evader wins overall {win(rows):5.1f} %  ({len(rows)} matches)')
    for i, name, keys in ((0, 'hunter', HUNTER_STYLES), (1, 'lidar', LIDARS), (2, 'blocks', BLOCKS)):
        print(f'  by {name:6s} ' + '  '.join(f'{k}: {win([r for r in rows if r[i] == k]):5.1f}' for k in keys))
    c = collections.Counter(r[3] for r in rows)
    print('  results  ' + ', '.join(f'{k} {n}' for k, n in c.most_common()))
    print(f'  matches with contact {sum(r[4] for r in rows)}')
    behind = [r for r in rows if r[5]]
    print(f'  Hunter ahead when we fled: {len(behind)} matches, Evader wins {win(behind):5.1f} %;'
          f'  stall used in {sum(r[6] for r in rows)} matches, wins there {win([r for r in rows if r[6]]):5.1f} %')
    return win(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=20, help='seeds per matrix cell (24 cells)')
    ap.add_argument('--first-seed', type=int, default=1000)
    ap.add_argument('--hunter-memory', action='store_true', help='Hunter chases the last-seen Evader position')
    ap.add_argument('--evader', action='append', default=[], metavar='KEY=VALUE')
    a = ap.parse_args()
    kw = {}
    for item in a.evader:
        k, v = item.split('=', 1)
        try:
            kw[k] = ast.literal_eval(v)
        except (ValueError, SyntaxError):
            kw[k] = v
    t0 = time.time()
    report(scorecard(a.seeds, kw, a.first_seed, memory=a.hunter_memory))
    print(f'  {time.time() - t0:.0f} s wall, evader kwargs {kw}, hunter memory {a.hunter_memory}')


if __name__ == '__main__':
    main()
