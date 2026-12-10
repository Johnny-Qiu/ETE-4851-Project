"""Evader bench vs Friday's strong opponent (2026-12-09, worker 55): low front LiDAR (12 m, 180 deg, blocked by the
8 in blocks) + high forward stereo camera (8 m, 90 deg, sees over them) = match2d profile 'strong_hybrid'.

Our Evader runs a dashboard profile (evader.EVADER_PROFILES, exactly as event_node gets it) with optional overrides;
setup as evader_bench.py (pinwheel, coin flip, random Hunter heading, sweep styles, cameras on). Every setting plays
the same seeds, so any two are paired (sign test).

    python simulation/match2d/hybrid_bench.py --seeds 60 --first-seed 5000 --processes 4 \
        --cell strong_hybrid:1.35 --cell strong_hybrid:1.5 \
        --setting typical --setting strong_short --setting strong_tall \
        --setting "strong_short+far=strong_short:min_hide_r=9,max_escape=17.5" --deploy split

Setting syntax: NAME or LABEL=PROFILE:k=v,k=v. min_hide_r (m) is a bench-only filter on hide poses (cover hides at
least this far from the centre); evader.py has no such option. --deploy split = FLEE 1.5 / everything else 1.0
(the car today), all15 = 1.5 everywhere. Cell OPP[:hunter m/s][:tall].
"""
import argparse
import collections
import math
import multiprocessing as mp
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import match2d
from match2d import Match, opponent_config, wrap
from rules_experiments import SWEEP_STYLES, sweep_points
from scorecard import sign_test_p, v6_layout
from robot_navigation import evader as evader_mod
from robot_navigation.evader import EVADER_PROFILES

_pose_ok = evader_mod.Evader._pose_ok


def _pose_ok_min_r(self, x, y, yaw):
    return _pose_ok(self, x, y, yaw) and math.hypot(x, y) >= getattr(self, 'bench_min_hide_r', 0.)


def parse_setting(text):
    label, _, rest = text.partition('=')
    if not rest:
        return label, label, {}
    prof, _, kv = rest.partition(':')
    kw = {}
    for item in filter(None, kv.split(',')):
        k, v = item.split('=', 1)
        try:
            kw[k] = float(v)
        except ValueError:
            kw[k] = {'True': True, 'False': False}.get(v, v)
    return label, prof, kw


def parse_cell(text):
    parts = text.split(':')
    return parts[0], float(parts[1]) if len(parts) > 1 and parts[1] else None, len(parts) > 2 and parts[2] == 'tall'


def one(args):
    seed, cell, setting, deploy, cameras = args[:5]
    car = dict(args[5]) if len(args) > 5 else {}
    opp, h_speed, tall = parse_cell(cell)
    label, prof, over = parse_setting(setting)
    style = SWEEP_STYLES[seed % len(SWEEP_STYLES)]
    _, n_blocks = v6_layout(seed)
    _, blocks = match2d.announced_blocks('pinwheel', seed)
    match2d.hunter_search_points = lambda st, rng: sweep_points(st, rng, blocks)
    kw = dict(EVADER_PROFILES[prof])
    over = dict(over)
    min_r = over.pop('min_hide_r', 0.)
    if 'max_escape' in over:
        over['max_escape'] = float(over['max_escape'])
    kw.update(over)
    kw['hide_seed'] = seed * 7919
    evader_mod.Evader._pose_ok = _pose_ok_min_r
    evader_mod.Evader.bench_min_hide_r = float(min_r)
    car.setdefault('max_speed', 1.5)
    if car['max_speed'] != 1.5:
        kw.setdefault('speed', car['max_speed'])
    mkw = dict(evader=match2d.CarConfig(**car))
    if deploy == 'split':
        mkw['evader_default_speed_limit'] = 1.0
    cfg = opponent_config(opp, seed=seed, hunter_style=style, n_blocks=n_blocks, block_layout='pinwheel',
                          hunter_spawn_yaw=None, hunter_tall=tall, evader_cameras=cameras, evader_kwargs=kw, **mkw)
    if h_speed:
        cfg.hunter.max_speed = h_speed
    m = Match(cfg)
    hx, hy = m.evader_sm.hide
    m.evader.pose = (*m.evader.pose[:2], wrap(math.atan2(hy, hx) + math.pi))
    m.run()
    ev = m.evader_sm
    return dict(seed=seed, cell=cell, setting=label, deploy=deploy, result=m.result,
                win=m.result.startswith('evader_wins'), hide_r=round(math.hypot(*ev.hide), 2),
                flee_reason=(ev.flee_reason or '-'), t=m.t)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seeds', type=int, default=60)
    ap.add_argument('--first-seed', type=int, default=5000)
    ap.add_argument('--cell', action='append', required=True)
    ap.add_argument('--setting', action='append', required=True)
    ap.add_argument('--deploy', default='split', help='split, all15 or split,all15 (paired)')
    ap.add_argument('--no-cameras', action='store_true')
    ap.add_argument('--evader-speed', type=float, default=1.5, help='our top speed, m/s (the Evader is told it)')
    ap.add_argument('--turn-radius', type=float, default=match2d.CarConfig.min_turn_radius, help='our car, m')
    ap.add_argument('--grip', type=float, default=None, help='our car: CarConfig.grip_accel, m/s^2')
    ap.add_argument('--processes', type=int, default=4)
    a = ap.parse_args()
    deploys = a.deploy.split(',')
    seeds = range(a.first_seed, a.first_seed + a.seeds)
    car = tuple(dict(max_speed=a.evader_speed, min_turn_radius=a.turn_radius, grip_accel=a.grip).items())
    jobs = [(s, c, st, d, not a.no_cameras, car) for c in a.cell for st in a.setting for d in deploys for s in seeds]
    t0 = time.time()
    with mp.Pool(a.processes) as pool:
        rows = pool.map(one, jobs, chunksize=2)
    key = lambda r: (r['cell'], r['setting'], r['deploy'])  # noqa: E731
    groups = collections.defaultdict(dict)
    for r in rows:
        groups[key(r)][r['seed']] = r
    print(f'Evader wins vs {a.cell}, seeds {a.first_seed}..{a.first_seed + a.seeds - 1}, cameras {not a.no_cameras}, '
          f'our car {dict(car)}')
    for k, g in groups.items():
        w = sum(r['win'] for r in g.values())
        losses = collections.Counter(r['result'] for r in g.values() if not r['win'])
        hr = sorted(r['hide_r'] for r in g.values())
        reasons = collections.Counter(r['flee_reason'].split(':')[0].split(' (')[0] for r in g.values())
        print(f'  {k[0]:20s} {k[1]:28s} {k[2]:6s} {w:3d}/{len(g)} ({100 * w / len(g):5.1f} %)  hide r median '
              f'{hr[len(hr) // 2]:.1f} m  losses {dict(losses)}  HIDE ended {dict(reasons.most_common(3))}')
    print('\nPaired (same cell, same seeds): A vs B  only-A / only-B  sign test p')
    names = list(groups)
    for i, ka in enumerate(names):
        for kb in names[i + 1:]:
            if ka[0] != kb[0]:
                continue
            ga, gb = groups[ka], groups[kb]
            oa = sum(ga[s]['win'] and not gb[s]['win'] for s in ga)
            ob = sum(gb[s]['win'] and not ga[s]['win'] for s in ga)
            print(f'  {ka[0]:20s} {ka[1] + "/" + ka[2]:30s} vs {kb[1] + "/" + kb[2]:30s} {oa:3d} / {ob:3d}  p = {sign_test_p(oa, ob):.3f}')
    print(f'  {time.time() - t0:.0f} s wall')


if __name__ == '__main__':
    main()
