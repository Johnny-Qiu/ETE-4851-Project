"""match2d twin of the CoppeliaSim Friday scripted Hunter (lua/opponent.lua typical_diff, role hunter) for our Evader.

Laptop T5 (2026-12-09): replays planner_1208h seed04 (all 4 simple runs lost): our typical Evader parks 12.5-13 m out,
the scripted Hunter (spawn 60 s at the origin, SCAN until 63 s, PATROL through the scenario's 12 patrol points, CHASE
= straight at us while it sees us, 360 deg 12 m, 1.0 m/s, 2.5 rad/s) sees it after ~1 m of patrol and drives in.
Tag = centre distance <= 0.55 m (the Lua chase stop; the CoppeliaSim referee counts that contact as the tag).

    python simulation/match2d/friday_hunter_twin.py --seeds 1-12 --heights 17,30
    python simulation/match2d/friday_hunter_twin.py --seeds 4 --forced-hide 12.69,-0.93,-164 -v
    python simulation/match2d/friday_hunter_twin.py --seeds 1-60 --compare minute_flee_away=True

--forced-hide puts our Evader at the CoppeliaSim hide (x, y, yaw deg) for one seed (the match2d hide draw differs).
"""
import argparse
import math
import multiprocessing as mp
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'coppeliasim', 'runtime'))
import match2d  # noqa: E402
from match2d import Match, MatchConfig, Sensor, diff_car, wrap  # noqa: E402
from robot_navigation.event_common import Decision, distance, zone  # noqa: E402
from robot_navigation.evader import EVADER_PROFILES  # noqa: E402
from scorecard import parse_kw, sign_test_p  # noqa: E402

TAG_M = .55


def friday_patrol(seed):
    """event3_scenarios.friday_scenario patrol + spawn heading (same rng draws)."""
    yaw = random.Random(seed * 101 + 3).uniform(-math.pi, math.pi)
    pts = [(r * math.cos(yaw + i * math.pi / 2), r * math.sin(yaw + i * math.pi / 2))
           for r in (4.5, 8., 11.5) for i in range(4)]
    return yaw, pts


class FridayHunter:
    def __init__(self, seed, move_at_s=63.):
        self.yaw, self.patrol = friday_patrol(seed)
        self.i, self.move_at_s = 0, move_at_s

    def tick(self, o):
        seen = [t for t in o.tracks if 0 <= o.now - t.seen < .3 and not t.known_post and not t.grey_block]
        if o.now < self.move_at_s:
            return Decision('SCAN', velocity=(0., 0.))
        if seen:
            t = min(seen, key=lambda t: distance(t.xy, o.pose))
            if distance(t.xy, o.pose) <= TAG_M:
                return Decision('SHOOT', velocity=(0., 0.), beep_s=.5)
            return Decision('INTERCEPT', goal=(t.x, t.y, math.atan2(t.y - o.pose[1], t.x - o.pose[0])), speed_limit=1.)
        q = self.patrol[self.i]
        if distance(o.pose, q) < .3:
            self.i = (self.i + 1) % len(self.patrol)
            q = self.patrol[self.i]
        return Decision('SEARCH', goal=(*q, math.atan2(q[1] - o.pose[1], q[0] - o.pose[0])), speed_limit=1.)


def one(args):
    seed, tall, ekw, forced, flee_speed = args
    car = diff_car()
    car.max_speed, car.max_yaw_rate, car.length, car.width = 1., 2.5, .4, .25
    yaw, _ = friday_patrol(seed)
    ekw = dict(ekw)
    ekw.setdefault('hide_seed', seed * 7919)
    cfg = MatchConfig(seed=seed, block_layout='pinwheel', hunter=car, hunter_sensors=(Sensor(12., 360., 0.),),
                      hunter_spawn_yaw=yaw, hunter_tall=tall, evader_kwargs=ekw,
                      evader=match2d.CarConfig(max_speed=flee_speed), evader_default_speed_limit=1.0)
    m = Match(cfg, hunter_factory=lambda c: FridayHunter(seed))
    ev = m.evader_sm
    if forced:
        x, y, yd = forced
        ev.hide, ev.hide_yaw = (x, y), math.radians(yd)
        ev.home = zone((x, y))
    hx, hy = ev.hide
    m.evader.pose = (0., 0., wrap(math.atan2(hy, hx) + math.pi))
    m.cfg.duration = 180.
    m.run()
    # tag: a SHOOT within TAG_M is valid when gap < 0.457 (match2d referee); count contact as a tag too
    win = m.result.startswith('evader_wins')
    return dict(seed=seed, tall=tall, result=m.result, win=win, hide=tuple(round(v, 2) for v in ev.hide),
                flee=ev.flee_reason or '-', t=round(m.t, 1), log=m.events,
                frames=[(f.t, f.evader, f.hunter) for f in m.frames[::10]])


def run(seeds, heights, ekw, forced, procs, flee_speed):
    jobs = [(s, h == 30, ekw, forced, flee_speed) for s in seeds for h in heights]
    with mp.Pool(procs) as p:
        return p.map(one, jobs)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seeds', default='1-12')
    ap.add_argument('--heights', default='17,30')
    ap.add_argument('--evader', action='append', default=[], metavar='K=V')
    ap.add_argument('--compare', action='append', default=[], metavar='K=V')
    ap.add_argument('--forced-hide', default=None)
    ap.add_argument('--flee-speed', type=float, default=1.5)
    ap.add_argument('--processes', type=int, default=max(1, min(4, (os.cpu_count() or 2) - 1)))
    ap.add_argument('-v', action='store_true')
    a = ap.parse_args()
    lo, _, hi = a.seeds.partition('-')
    seeds = list(range(int(lo), int(hi or lo) + 1))
    heights = [int(h) for h in a.heights.split(',')]
    forced = tuple(float(v) for v in a.forced_hide.split(',')) if a.forced_hide else None
    base = dict(EVADER_PROFILES['typical'])
    base.update(parse_kw(a.evader))
    rows = run(seeds, heights, base, forced, a.processes, a.flee_speed)
    def show(rs, label):
        w = sum(r['win'] for r in rs)
        print(f'{label}: {w}/{len(rs)} Evader wins')
        for r in rs:
            if a.v or not r['win']:
                print(f"  seed {r['seed']:3d} {'30' if r['tall'] else '17'} cm  {r['result']:32s} t {r['t']:6.1f}  hide {r['hide']}  flee: {r['flee']}")
                if a.v:
                    for e in r['log']:
                        print('     ', e)
                    for t, e, h in r['frames']:
                        if t >= 60:
                            print(f'      {t:6.1f} us {e[0]:6.2f} {e[1]:6.2f}  hunter ' + (f'{h[0]:6.2f} {h[1]:6.2f}' if h else '-'))
    show(rows, 'base')
    if a.compare:
        var = dict(base)
        var.update(parse_kw(a.compare))
        rows2 = run(seeds, heights, var, forced, a.processes, a.flee_speed)
        show(rows2, 'variant ' + ' '.join(a.compare))
        better = sum(r2['win'] and not r1['win'] for r1, r2 in zip(rows, rows2))
        worse = sum(r1['win'] and not r2['win'] for r1, r2 in zip(rows, rows2))
        print(f'paired: variant better {better}, worse {worse}, p = {sign_test_p(better, worse):.3f}')


if __name__ == '__main__':
    main()
