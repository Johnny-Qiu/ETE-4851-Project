"""Evader bench on the Event 3 pinwheel field, short and tall opponents (2026-12-07).

Setup = v8.2 match day (EVADER_TUNING_LOG.md): 20 ft pinwheel with the referee's coin flip per seed, random Hunter
spawn heading, our car placed facing away from its randomly drawn hide, 9 Hunter search styles
(rules_experiments.SWEEP_STYLES, one per seed), v8 match-day Evader settings per opponent. Every seed is played in
each cell: opponent (typical / strong) x height (short = its sensor below 8 in, cover hides us; tall = it sees over
blocks and posts). Johnny's planning assumption: half the teams are tall, so 'mix' = the mean of short and tall.

    python simulation/match2d/evader_bench.py --seeds 60 --first-seed 6000                 (tuning)
    python simulation/match2d/evader_bench.py --seeds 126                                  (evaluation, 5000+)
    python simulation/match2d/evader_bench.py --v10 --cameras                              (v10 match day, 504 matches)
    python simulation/match2d/evader_bench.py --v10 --cameras --compare-cameras            (fusion on vs off)
    python simulation/match2d/evader_bench.py --v10 --cameras --opponents typical --match hunter_range=12.
    python simulation/match2d/evader_bench.py --cameras --tall-set cover_hides=False --compare stealth=False
    python simulation/match2d/evader_bench.py --opponents typical --match evader_max_speed=1.5 --compare follower_lat_accel=0

--evader / --tall-set / --short-set: Evader tunables for all / tall-only / short-only cells (the Evader is told the
opponent's height before the match: the robots are on the field and the detector names the team). --compare runs the
same matches again with extra tunables (all cells, or prefix tall: / short: / typical: / strong:) and gives a paired
sign test.
"""
import argparse
import collections
import math
import multiprocessing as mp
import random
import time

import match2d
from match2d import OPPONENTS, Match, Sensor, opponent_config, wrap
from rules_experiments import PER, SWEEP_STYLES, sweep_points
from scorecard import evader_kwargs_for, parse_kw, sign_test_p, v6_layout


# v10 match-day settings per (opponent, height) cell, on top of rules_experiments.PER (EVADER_TUNING_LOG.md v10).
V10_ALL = dict(discover_cap_m=-.5)
V10 = {('typical', False): dict(cover_hides=False, open_hide_r=(12.5, 13.), max_escape=15., discover_s=.6),
       ('typical', True): dict(cover_hides=False, open_hide_r=(12.5, 13.), max_escape=15., discover_s=.6),
       ('strong', False): dict(),
       ('strong', True): dict(discover_s=1.)}


def one(args):
    seed, opp, tall, kw, cameras, match_kw = args
    style = SWEEP_STYLES[seed % len(SWEEP_STYLES)]
    _, n_blocks = v6_layout(seed)
    from match2d import announced_blocks
    _, blocks = announced_blocks('pinwheel', seed)
    match2d.hunter_search_points = lambda st, rng: sweep_points(st, rng, blocks)
    kw = dict(kw)
    if kw.get('hide_pick', 'random') == 'random':
        kw['hide_pick'] = 'random'
        kw.setdefault('hide_seed', seed * 7919 + (opp == 'strong'))
    match_kw = dict(match_kw)
    lat = kw.pop('follower_lat_accel', None)   # our follower's curve cap (GoalFollower.max_lat_accel; 0 = off)
    e_speed = match_kw.pop('evader_max_speed', None)   # our car's top speed (CoppeliaSim controller:=simple = 1.0)
    if e_speed is not None:
        match_kw['evader'] = match2d.CarConfig(max_speed=float(e_speed))
    f_speed = match_kw.pop('flee_max_speed', None)     # the car's real split: FLEE at this, everything else at 1.0
    if f_speed is not None:
        match_kw['evader'] = match2d.CarConfig(max_speed=float(f_speed))
        match_kw['evader_default_speed_limit'] = 1.0
    h_range = match_kw.pop('hunter_range', None)   # override the opponent's detection range (m)
    if h_range is not None:
        sens = OPPONENTS[opp]['hunter_sensors']
        match_kw['hunter_sensors'] = tuple(Sensor(min(h_range, max(x.range for x in sens)) if x is not sens[0] else h_range,
                                                  x.fov_deg, x.confirm_s) for x in sens)
    ekw = evader_kwargs_for(opp, kw, PER)
    if h_range is not None and 'hunter_range' not in kw:
        ekw['hunter_range'] = h_range                  # the Evader is told the opponent's range
    m = Match(opponent_config(opp, seed=seed, hunter_style=style, n_blocks=n_blocks, block_layout='pinwheel',
                              hunter_spawn_yaw=None, hunter_tall=tall, evader_cameras=cameras,
                              evader_kwargs=ekw, **match_kw))
    if lat is not None:
        m.nav['evader'].max_lat_accel = float(lat)
    hx, hy = m.evader_sm.hide
    m.evader.pose = (*m.evader.pose[:2], wrap(math.atan2(hy, hx) + math.pi))   # facing away from the hide
    m.run()
    ev = m.evader_sm
    return dict(seed=seed, opp=opp, tall=tall, style=style, result=m.result, win=m.result.startswith('evader_wins'),
                hide=tuple(round(v, 2) for v in ev.hide), flee_reason=(ev.flee_reason or '-'), t=m.t,
                discovered=m.discovered, fused=(m.fused.stats if m.fused else None))


def cell_kw(base, tall_kw, short_kw, opp_kw, opp, tall, v10=False):
    out = {**V10_ALL, **V10[(opp, tall)]} if v10 else {}
    out.update(base)
    out.update(opp_kw.get(opp, {}))
    out.update(tall_kw if tall else short_kw)
    return out


def jobs_for(a, extra=None):
    extra = extra or {}
    jobs = []
    for s in range(a.first_seed, a.first_seed + a.seeds):
        for opp in a.opponents:
            for tall in a.heights:
                kw = cell_kw(a.kw, a.tall_kw, a.short_kw, a.opp_kw, opp, tall, a.v10)
                for k, v in extra.items():
                    if k == 'cameras':
                        continue
                    scope, _, key = k.rpartition(':')
                    if scope in ('', opp, 'tall' if tall else 'short'):
                        kw[key] = v
                cams = extra.get('cameras', a.cameras)
                jobs.append((s, opp, tall, kw, cams, a.match_kw))
    return jobs


def report(rows, title=''):
    if title:
        print(title)
    cells = collections.defaultdict(list)
    for r in rows:
        cells[(r['opp'], r['tall'])].append(r)
    for opp in dict.fromkeys(r['opp'] for r in rows):
        parts = []
        rates = []
        for tall in (False, True):
            rs = cells.get((opp, tall))
            if rs:
                w = sum(r['win'] for r in rs)
                rates.append(100 * w / len(rs))
                parts.append(f"{'tall' if tall else 'short'} {w:3d}/{len(rs)} ({rates[-1]:5.1f} %)")
        mix = f'  mix {sum(rates) / len(rates):5.1f} %' if len(rates) == 2 else ''
        print(f'  {opp:8s} ' + '   '.join(parts) + mix)
    c = collections.Counter(r['result'] for r in rows if not r['win'])
    print('  losses   ' + ', '.join(f'{k} {n}' for k, n in c.most_common()))
    reasons = collections.Counter(r['flee_reason'].split(':')[0].split(' (')[0] for r in rows)
    print('  HIDE ended by  ' + ', '.join(f'{k} {n}' for k, n in reasons.most_common()))


def compare(base, var, label):
    print(f'\nPaired: baseline vs {label}')
    groups = collections.defaultdict(lambda: [0, 0, 0, 0, 0])
    for r0, r1 in zip(base, var):
        assert (r0['seed'], r0['opp'], r0['tall']) == (r1['seed'], r1['opp'], r1['tall'])
        for g in ('all', f"{r0['opp']}/{'tall' if r0['tall'] else 'short'}", r0['opp']):
            x = groups[g]
            x[0] += r0['win']; x[1] += r1['win']; x[2] += r0['win'] and not r1['win']; x[3] += r1['win'] and not r0['win']; x[4] += 1
    for g, (w0, w1, a, b, n) in sorted(groups.items()):
        print(f'  {g:15s} base {w0:3d}/{n}  variant {w1:3d}/{n}  only base {a:3d}  only variant {b:3d}  p = {sign_test_p(a, b):.3f}')


def run(jobs, processes):
    with mp.Pool(processes) as pool:
        return pool.map(one, jobs, chunksize=2)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seeds', type=int, default=126)
    ap.add_argument('--first-seed', type=int, default=5000)
    ap.add_argument('--opponents', default='typical,strong')
    ap.add_argument('--heights', default='short,tall')
    ap.add_argument('--cameras', action='store_true', help='Evader cameras + LiDAR fusion')
    ap.add_argument('--v10', action='store_true', help='v10 match-day settings per cell (use with --cameras)')
    ap.add_argument('--compare-cameras', action='store_true', help='variant = baseline with cameras toggled')
    ap.add_argument('--evader', action='append', default=[], metavar='K=V')
    ap.add_argument('--tall-set', action='append', default=[], metavar='K=V')
    ap.add_argument('--short-set', action='append', default=[], metavar='K=V')
    ap.add_argument('--typical-set', action='append', default=[], metavar='K=V')
    ap.add_argument('--strong-set', action='append', default=[], metavar='K=V')
    ap.add_argument('--match', action='append', default=[], metavar='K=V', help='MatchConfig field')
    ap.add_argument('--compare', action='append', default=[], metavar='[scope:]K=V')
    ap.add_argument('--losses', action='store_true')
    ap.add_argument('--processes', type=int, default=None)
    a = ap.parse_args()
    a.opponents = a.opponents.split(',')
    a.heights = [h == 'tall' for h in a.heights.split(',')]
    a.kw, a.tall_kw, a.short_kw = parse_kw(a.evader), parse_kw(a.tall_set), parse_kw(a.short_set)
    a.opp_kw = {'typical': parse_kw(a.typical_set), 'strong': parse_kw(a.strong_set)}
    a.match_kw = parse_kw(a.match)
    t0 = time.time()
    base = run(jobs_for(a), a.processes)
    report(base, f'Evader wins, pinwheel, seeds {a.first_seed}..{a.first_seed + a.seeds - 1}, cameras {a.cameras}')
    if a.losses:
        for r in base:
            if not r['win']:
                print(f"    loss seed {r['seed']} {r['opp']} {'tall' if r['tall'] else 'short'} {r['style']}: {r['result']} "
                      f"t={r['t']:.0f} hide={r['hide']} reason={r['flee_reason']}")
    if a.compare or a.compare_cameras:
        extra = parse_kw(a.compare)
        if a.compare_cameras:
            extra['cameras'] = not a.cameras
        var = run(jobs_for(a, extra), a.processes)
        report(var, f'\nVariant {extra}:')
        compare(base, var, extra)
    print(f'  {time.time() - t0:.0f} s wall; kw {a.kw} tall {a.tall_kw} short {a.short_kw} opp {a.opp_kw} match {a.match_kw}')


if __name__ == '__main__':
    main()
