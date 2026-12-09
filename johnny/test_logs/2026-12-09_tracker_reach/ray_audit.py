"""Ray audit of CoppeliaSim Hunter runs: how many LiDAR rays hit the scripted Evader during SEARCH/GUARD.

For each run: opponent pose (trace 'opponent'), our pose (trace 'samples'), scenario obstacles (blocks + posts occlude).
Front 180 deg LiDAR at x=0.1397 m. Counts rays hitting the opponent's 0.4 x 0.25 m box first, at 1 deg (CoppeliaSim)
and 0.72 deg (RPLIDAR C1 spec), and reports when the old tracker gate (range <= 8 m and >= 3 points) and a relaxed
one (range <= 12 m and >= 2 points) would first be met, vs the first INTERCEPT in match.log.
usage: python3 ray_audit.py RUN_DIR [RUN_DIR ...]
"""
import bisect
import json
import math
import sys
from pathlib import Path


def box_edges(x, y, yaw, L, W):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in ((L / 2, W / 2), (-L / 2, W / 2), (-L / 2, -W / 2), (L / 2, -W / 2))]
    return [(pts[i], pts[(i + 1) % 4]) for i in range(4)]


def ray_hit(ox, oy, a, edges):
    dx, dy = math.cos(a), math.sin(a)
    best = math.inf
    for (x1, y1), (x2, y2) in edges:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
        u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
        if t > 0 and 0 <= u <= 1:
            best = min(best, t)
    return best


def count(pose, opp, obstacles, inc):
    x, y, yaw = pose
    ox, oy = x + .1397 * math.cos(yaw), y + .1397 * math.sin(yaw)
    oe = box_edges(opp[0], opp[1], opp[2], .4, .25)
    obs = [box_edges(*o[:5]) for o in obstacles]
    rng = math.hypot(opp[0] - ox, opp[1] - oy)
    n = 0
    k = int(math.pi / 2 / inc)
    for i in range(-k, k + 1):
        a = yaw + i * inc
        d = ray_hit(ox, oy, a, oe)
        if d > 12:
            continue
        if any(ray_hit(ox, oy, a, e) < d for e in obs):
            continue
        n += 1
    return rng, n


def main():
    for run in map(Path, sys.argv[1:]):
        tr = json.loads((run / 'trace.json').read_text())
        sc = json.loads((run / 'scenario.json').read_text())
        obstacles = sc['opponent']['obstacles']
        states = [json.loads(l) for l in (run / 'match.log').read_text().splitlines() if l.startswith('{"elapsed_s"')]
        first_int = next((s['elapsed_s'] for s in states if s['state'] in ('INTERCEPT', 'REACQUIRE')), None)
        # trace t runs ahead of the referee clock (match.log elapsed_s): match the pose of a later transition
        ref = next(s for s in states[2:] if math.hypot(*s['pose'][:2]) > .3)
        near = min(tr['samples'], key=lambda q: math.hypot(q['x'] - ref['pose'][0], q['y'] - ref['pose'][1]))
        off = near['t'] - ref['elapsed_s']
        opp = sorted(tr['opponent'], key=lambda o: o['t'])
        ot = [o['t'] for o in opp]
        res = json.loads((run / 'result.json').read_text()).get('result')
        firsts = {}
        windows = []
        since = {}

        def held(key, ok, t, rng, n):
            # confirmed = condition true on every sample for >= 0.25 s (tracker min_hits 3 at 10 Hz)
            if not ok:
                since.pop(key, None)
                return
            t0 = since.setdefault(key, t)
            if t - t0 >= .25:
                firsts.setdefault(key + '_confirmed', (t, rng, n))
        for smp in tr['samples']:
            t = smp['t'] - off
            if t < 63 or (first_int and t > first_int + .5) or t > 100:
                continue
            j = bisect.bisect_right(ot, smp['t']) - 1
            if j < 0:
                continue
            o = opp[j]
            for name, inc in (('sim1deg', math.radians(1)), ('c1_072deg', math.radians(.72))):
                rng, n = count((smp['x'], smp['y'], smp['yaw']), (o['x'], o['y'], o['yaw']), obstacles, inc)
                if name == 'sim1deg' and n > 0 and (not windows or t - windows[-1][0] > 1.9):
                    windows.append((t, rng, n))
                if n >= 1:
                    firsts.setdefault(name + '_any', (t, rng, n))
                held(name + '_old8m3pt', rng <= 8 and n >= 3, t, rng, n)
                held(name + '_12m3pt', rng <= 12 and n >= 3, t, rng, n)
                held(name + '_12m2pt', rng <= 12 and n >= 2, t, rng, n)
        print(f'{run.name}: {res}, first INTERCEPT {first_int} (referee s; trace t = referee + {off:.2f})')
        for k in sorted(firsts):
            t, r, n = firsts[k]
            print(f'    {k:22s} t {t:6.2f}  range {r:5.2f} m  rays {n}')
        print('    sim 1deg hits (every ~2 s): ' + '  '.join(f'{t:.1f}s/{r:.1f}m/{n}' for t, r, n in windows[:16]))


if __name__ == '__main__':
    main()
