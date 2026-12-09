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
    ...#cam=10 | #cam=oracle   over-the-block camera upper bound (overblock.py): opponent 10 in tall, or the
                               Hunter knows every parked position from 1:00 (ceiling). Goes last: default@x=1#cam=12
        ...#cam=10:ambush      with the fix, wait in the block's shadow instead of charging (overblock.AmbushHunter)
        ...#cam=10:par=0.15    sideways lens travel needed for a fix (default 0.3 m)
        ...#cam=10:ambush:beh=2.5   wait 2.5 m past the block's face (on the escape line; default 0.55 m)
The Hunter sees cinder blocks as grey_block tracks (as the real tracker will report them).

Opponents (--opponent): ours | diff | diff_post | an opponents.LEAGUE name | a comma list | 'league' (all of
them: our Evader, its diff-drive versions and the scripted opponents). With several opponents the report gives
the win rate per opponent, the mean and the WORST one; tune for the worst, not the mean.

    python simulation/match2d/hunter_bench.py --seeds 10 --opponent league default
    python simulation/match2d/hunter_bench.py --seeds 30 --opponent league --field pinwheel default
"""
import argparse
import collections
import itertools
import multiprocessing as mp
import random
import time

import match2d
import opponents
from match2d import Match, MatchConfig
from robot_navigation import hunter as H

LIDARS = (12.,)   # m; Johnny 2026-12-06: assume every team has a 12 m LiDAR like our RPLIDAR C1 (both cars)
BLOCKS = (1, 3, 5)
# v10 / v10diff: our own Evader with the v10 'typical' match-day profile (parks in the open 11-13 m out, facing the
# centre, flees on sight), on our 4WS car / on a diff-drive car: the open-hide strategy other teams may also use.
V10_OPPONENTS = ('v10', 'v10diff')
LEAGUE = ('ours', 'diff', 'diff_post') + opponents.LEAGUE + V10_OPPONENTS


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
    seed, name, lidar, blocks, noise, hspeed, opponent, sensing, layout, spawn_yaw = job
    spec, _, cam = name.partition('#cam=')
    base, _, attrs = spec.partition('@')
    cam_opts = cam.split(':')
    kw = hunter_kwargs(base)
    sets = {k: float(v) for k, v in (p.split('=') for p in attrs.split(',') if p)}

    def factory(car):
        h = H.Hunter(**kw, length=car.length, width=car.width)
        for k, v in sets.items():
            setattr(h, k, v)
        return h

    ekw = {}
    if opponent in V10_OPPONENTS:
        from robot_navigation.evader import EVADER_PROFILES
        ekw = dict(EVADER_PROFILES['typical'], hide_seed=seed * 7919 + blocks)
    cfg = MatchConfig(seed=seed, lidar_range=lidar, n_blocks=blocks, hunter_sees_blocks=True, track_noise=noise,
                      evader_model={'v10': 'ours', 'v10diff': 'diff'}.get(opponent, opponent), evader_kwargs=ekw,
                      sensing=sensing, block_layout=layout,
                      hunter_spawn_yaw=spawn_yaw,
                      overblock_cam=None if not cam else cam_opts[0] if cam_opts[0] == 'oracle' else float(cam_opts[0]) * match2d.IN,
                      overblock_ambush='ambush' in cam_opts,
                      overblock_parallax_m=float(dict(o.split('=') for o in cam_opts if '=' in o).get('par', .3)),
                      overblock_behind_m=float(dict(o.split('=') for o in cam_opts if '=' in o).get('beh', .55)))
    cfg.hunter.max_speed = hspeed
    m = Match(cfg, hunter_factory=factory)
    result = m.run()
    return name, lidar, blocks, result, m.discovered, opponent, seed, m.cam.first if m.cam else None


def hunter_won(result):
    return result.startswith('hunter_wins') or result == 'evader_out_of_bounds'


def report(names, rows, seeds):
    opps = list(dict.fromkeys(r[5] for r in rows))
    for n in names:
        rs = [r for r in rows if r[0] == n]
        found = sorted(r[4] for r in rs if r[4] is not None)
        rate = lambda sel: 100 * sum(hunter_won(r[3]) for r in sel) / max(1, len(sel))  # noqa: E731
        if len(opps) > 1:
            per = {o: rate([r for r in rs if r[5] == o]) for o in opps}
            worst = min(per, key=per.get)
            print(f'{n:34s} Hunter mean {rate(rs):5.1f} %  worst {per[worst]:5.1f} % ({worst})  '
                  f'discovered {len(found)}/{len(rs)} median {found[len(found) // 2] if found else -1:5.1f} s')
            print('    ' + '  '.join(f'{o} {v:3.0f}' for o, v in per.items()))
        else:
            cells = '  '.join(f'L{li:g}/B{bl}:{rate([r for r in rs if r[1] == li and r[2] == bl]):3.0f}'
                              for li, bl in sorted({(r[1], r[2]) for r in rs}))
            print(f'{n:34s} Hunter {rate(rs):5.1f} %  '
                  f'discovered {len(found)}/{len(rs)} median {found[len(found) // 2] if found else -1:5.1f} s  | {cells}')
        print('    ' + ', '.join(f'{k} {v}' for k, v in collections.Counter(r[3] for r in rs).most_common()))
        if '#cam=' in n:
            fixes = sorted(r[7] for r in rs if r[7] is not None)
            print(f'    camera fix in {len(fixes)}/{len(rs)} matches, median {fixes[len(fixes) // 2] if fixes else -1:.1f} s')
        odd = collections.Counter((r[5], r[3]) for r in rs if r[3] not in ('hunter_wins_hit', 'evader_wins_extracted'))
        if odd:
            print('    other results by opponent: ' + ', '.join(f'{o} {res} {v}' for (o, res), v in odd.most_common()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('variants', nargs='+')
    ap.add_argument('--seeds', type=int, default=20, help='seeds per cell (cells = LiDAR ranges x block counts)')
    ap.add_argument('--first-seed', type=int, default=5000)
    ap.add_argument('--noise', type=float, default=MatchConfig.track_noise, help='tracker position noise, m (1 sigma)')
    ap.add_argument('--hunter-speed', type=float, default=1.2, help='Hunter top speed, m/s (Evader stays 1.2)')
    ap.add_argument('--opponent', default='ours', help="Evader model(s): a name, a comma list, or 'league'")
    ap.add_argument('--processes', type=int, default=None, help='worker processes (default: all cores)')
    ap.add_argument('--losses', action='store_true', help='list every match the Hunter lost (to replay one)')
    ap.add_argument('--sensing', default='scan', choices=('scan', 'points'), help="'points' = the old optimistic sensing")
    ap.add_argument('--field', default='random', choices=('random', 'pinwheel', 'ccw', 'cw'),
                    help="cinder blocks: 'random' (1/3/5 anywhere) or the announced layout of the proposed rules "
                         "(event_blocks.json; 'pinwheel' = coin flip per seed, cells are then LiDAR range only)")
    ap.add_argument('--lidar', default=','.join(f'{x:g}' for x in LIDARS),
                    help='LiDAR range(s) in m for both cars, comma list (each is a bench cell)')
    ap.add_argument('--spawn-yaw', default='random',
                    help="Hunter heading when placed at the origin: 'random' (drawn per seed) or radians")
    a = ap.parse_args()
    lidars = tuple(float(x) for x in a.lidar.split(','))
    spawn_yaw = None if a.spawn_yaw == 'random' else float(a.spawn_yaw)
    opps = LEAGUE if a.opponent == 'league' else tuple(a.opponent.split(','))
    bad = [o for o in opps if o not in LEAGUE + opponents.FRIDAY]
    if bad:
        ap.error(f'unknown opponent(s) {bad}; choose from {LEAGUE + opponents.FRIDAY}')
    blocks = BLOCKS if a.field == 'random' else (4,)
    jobs = [(s, n, li, bl, a.noise, a.hunter_speed, o, a.sensing, a.field, spawn_yaw) for n in a.variants for o in opps
            for li, bl in itertools.product(lidars, blocks) for s in range(a.first_seed, a.first_seed + a.seeds)]
    t0 = time.time()
    with mp.Pool(a.processes) as pool:
        rows = pool.map(one, jobs, chunksize=4)
    report(a.variants, rows, a.seeds)
    if a.losses:
        for r in sorted((r for r in rows if not hunter_won(r[3])), key=lambda r: (r[0], r[5], r[6])):
            print(f'  lost  {r[0]:20s} {r[5]:9s} seed {r[6]} L{r[1]:g}/B{r[2]}  {r[3]}  discovered {r[4]}')
    print(f'{time.time() - t0:.0f} s wall, {len(rows)} matches')


if __name__ == '__main__':
    main()
