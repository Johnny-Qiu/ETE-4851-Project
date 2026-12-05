"""Evader scorecard.

v6 suite (default since 2026-12-05): one field layout per seed (random Hunter search style and 1 / 3 / 5 cinder
blocks from the seed), played once against each opponent profile (match2d.OPPONENTS: 'typical' = slower
differential drive with a 360 deg LiDAR, 'strong' = faster differential drive with front 180 deg LiDAR + stereo
camera and a memory of where it last saw us). Many layouts, few repeats: a layout that is bad for the Evader no
longer counts 24 times.

    python simulation/match2d/scorecard.py --seeds 120 --first-seed 5000           (evaluation, 240 matches)
    python simulation/match2d/scorecard.py --seeds 60 --first-seed 6000            (tuning, 120 matches)
    python simulation/match2d/scorecard.py --seeds 60 --first-seed 6000 --compare leave_mode=patient
    python simulation/match2d/scorecard.py --seeds 60 --evader-typical leave_mode=patient

--compare runs the baseline and baseline + the given tunables on the same matches and counts the matches only one
of them wins: with the same fields on both sides that is a much tighter test than two separate win rates.

Legacy suite (v0-v5 numbers in EVADER_TUNING_LOG.md): 4 Hunter styles x LiDAR 6 / 10 m x 1 / 3 / 5 blocks x seeds,
the Hunter a copy of our car:
    python simulation/match2d/scorecard.py --suite legacy --seeds 10 --first-seed 2000
    python simulation/match2d/scorecard.py --suite legacy --seeds 10 --first-seed 2000 --hunter-memory

Rule violations count as losses.
"""
import argparse
import ast
import collections
import itertools
import math
import multiprocessing as mp
import random
import time

from match2d import HUNTER_STYLES, OPPONENTS, Match, MatchConfig, opponent_config

LIDARS = (6., 10.)
BLOCKS = (1, 3, 5)
V6_OPPONENTS = ('typical', 'strong')
EVADER_SPEED_PER_MPS = 1.5 / 1.2   # Evader(speed=1.5) plans for our car capped at 1.2 m/s


def _row(key, m):
    ev = m.evader_sm
    behind = ev.flee_margin is not None and ev.flee_margin < 0   # Hunter ahead of us on the best route when we fled
    return dict(key=key, result=m.result, win=m.result.startswith('evader_wins'), contact=m.contacts > 0,
                behind=behind, stalled=ev.stall_count > 0, flee_margin=ev.flee_margin, flee_reason=ev.flee_reason)


def one_legacy(args):
    seed, style, lidar, blocks, kw, memory = args
    m = Match(MatchConfig(seed=seed, hunter_style=style, lidar_range=lidar, n_blocks=blocks, evader_kwargs=kw,
                          hunter_memory=memory))
    m.run()
    return _row((style, lidar, blocks, seed), m)


def v6_layout(seed):
    rng = random.Random(seed * 7919 + 17)
    return rng.choice(HUNTER_STYLES), rng.choice(BLOCKS)


def evader_kwargs_for(opp, kw, per_opp):
    """Base tunables + per-opponent ones; the Evader knows the opponent's top speed (hunter_speed)."""
    out = dict(kw)
    out.update(per_opp.get(opp, {}))
    h = OPPONENTS[opp].get('hunter', {})
    if 'hunter_speed' not in out and 'max_speed' in h:
        out['hunter_speed'] = EVADER_SPEED_PER_MPS * h['max_speed']
    return out


def one_v6(args):
    seed, opp, kw, force_style = (*args, None)[:4]
    style, blocks = v6_layout(seed)
    style = force_style or style
    m = Match(opponent_config(opp, seed=seed, hunter_style=style, n_blocks=blocks, evader_kwargs=kw))
    m.run()
    return _row((opp, style, blocks, seed), m)


def run(jobs, fn, processes=None):
    with mp.Pool(processes) as pool:
        return pool.map(fn, jobs, chunksize=4)


def scorecard(seeds, kw, first_seed=1000, processes=None, memory=False):
    """Legacy suite (kept so older numbers can be reproduced)."""
    jobs = [(s, st, li, bl, kw, memory) for st, li, bl in itertools.product(HUNTER_STYLES, LIDARS, BLOCKS)
            for s in range(first_seed, first_seed + seeds)]
    return run(jobs, one_legacy, processes)


def scorecard_v6(seeds, kw, first_seed=5000, per_opp=None, opponents=V6_OPPONENTS, processes=None, hunter_style=None):
    per_opp = per_opp or {}
    jobs = [(s, opp, evader_kwargs_for(opp, kw, per_opp), hunter_style) for s in range(first_seed, first_seed + seeds)
            for opp in opponents]
    return run(jobs, one_v6, processes)


def pct(rows):
    return 100 * sum(r['win'] for r in rows) / max(1, len(rows))


def report(rows, group_names):
    print(f'Evader wins overall {pct(rows):5.1f} %  ({len(rows)} matches)')
    for i, name in enumerate(group_names):
        keys = sorted({r['key'][i] for r in rows}, key=str)
        print(f'  by {name:8s} ' + '  '.join(f'{k}: {pct([r for r in rows if r["key"][i] == k]):5.1f}' for k in keys))
    c = collections.Counter(r['result'] for r in rows)
    print('  results  ' + ', '.join(f'{k} {n}' for k, n in c.most_common()))
    print(f'  matches with contact {sum(r["contact"] for r in rows)}')
    behind = [r for r in rows if r['behind']]
    stalled = [r for r in rows if r['stalled']]
    print(f'  Hunter ahead when we fled: {len(behind)} matches, Evader wins {pct(behind):5.1f} %;'
          f'  stall used in {len(stalled)} matches, wins there {pct(stalled):5.1f} %')
    reasons = collections.Counter((r['flee_reason'] or '-').split(':')[0].split(' (')[0] for r in rows)
    print('  HIDE ended by  ' + ', '.join(f'{k} {n}' for k, n in reasons.most_common()))
    return pct(rows)


def sign_test_p(a, b):
    """Two-sided exact binomial test on discordant matches (a only-base wins, b only-variant wins)."""
    n, k = a + b, min(a, b)
    if n == 0:
        return 1.
    return min(1., 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n)


def compare(base, variant, label):
    by = collections.defaultdict(lambda: [0, 0, 0, 0, 0])
    for r0, r1 in zip(base, variant):
        assert r0['key'] == r1['key']
        for g in ('all', r0['key'][0]):
            by[g][0] += r0['win']
            by[g][1] += r1['win']
            by[g][2] += r0['win'] and not r1['win']
            by[g][3] += r1['win'] and not r0['win']
            by[g][4] += 1
    print(f'\nCompare baseline vs {label} on the same {len(base)} matches')
    for g, (w0, w1, a, b, m) in by.items():
        print(f'  {g:8s} baseline {w0:3d}/{m}  variant {w1:3d}/{m}   only baseline {a:3d}  only variant {b:3d}'
              f'   sign test p = {sign_test_p(a, b):.3f}')


def parse_kw(items):
    kw = {}
    for item in items:
        k, v = item.split('=', 1)
        try:
            kw[k] = ast.literal_eval(v)
        except (ValueError, SyntaxError):
            kw[k] = v
    return kw


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--suite', choices=('v6', 'legacy'), default='v6')
    ap.add_argument('--seeds', type=int, default=None,
                    help='v6: field layouts (default 120); legacy: seeds per cell (default 20)')
    ap.add_argument('--first-seed', type=int, default=None, help='v6 default 5000 (evaluation); legacy default 1000')
    ap.add_argument('--hunter-memory', action='store_true', help='legacy only: Hunter chases the last-seen Evader spot')
    ap.add_argument('--evader', action='append', default=[], metavar='KEY=VALUE', help='Evader tunable, all opponents')
    for opp in V6_OPPONENTS:
        ap.add_argument(f'--evader-{opp}', action='append', default=[], metavar='KEY=VALUE',
                        help=f'Evader tunable against the {opp} opponent only')
    ap.add_argument('--opponents', default=','.join(V6_OPPONENTS), help='v6: comma list, e.g. strong')
    ap.add_argument('--hunter-style', default=None, help="v6: force one search style for every layout, e.g. posts")
    ap.add_argument('--compare', action='append', default=[], metavar='KEY=VALUE',
                    help='also run baseline + these tunables on the same matches and compare (v6 suite)')
    a = ap.parse_args()
    kw = parse_kw(a.evader)
    t0 = time.time()
    if a.suite == 'legacy':
        report(scorecard(a.seeds or 20, kw, a.first_seed or 1000, memory=a.hunter_memory),
               ('hunter', 'lidar', 'blocks'))
        print(f'  {time.time() - t0:.0f} s wall, evader kwargs {kw}, hunter memory {a.hunter_memory}')
        return
    per_opp = {opp: parse_kw(getattr(a, f'evader_{opp}')) for opp in V6_OPPONENTS}
    seeds, first = a.seeds or 120, a.first_seed or 5000
    opps = tuple(a.opponents.split(','))
    base = scorecard_v6(seeds, kw, first, per_opp, opps, hunter_style=a.hunter_style)
    report(base, ('opponent', 'hunter', 'blocks'))
    if a.compare:
        ckw = parse_kw(a.compare)
        variant = scorecard_v6(seeds, {**kw, **ckw}, first, per_opp, opps, hunter_style=a.hunter_style)
        print(f'\nVariant {ckw}:')
        report(variant, ('opponent', 'hunter', 'blocks'))
        compare(base, variant, ckw)
    print(f'  {time.time() - t0:.0f} s wall, seeds {first}..{first + seeds - 1}, evader kwargs {kw}, '
          f'per opponent {per_opp}')


if __name__ == '__main__':
    main()
