"""Does the ground-clutter filter hide a real robot on clean ground? (laptop T2, 2026-12-09)

match2d twin of the CoppeliaSim batch laptop_1209_hu_cf (Hunter simple vs the scripted Friday Evader, no clutter), each
case run with ClutterFilter off and on. The blob rule is the batch's tracker setting: 12 m, 2 points beyond 8 m.
Counts every scan in which the tracker has the Evader and the filter hides it.

    python simulation/match2d/clutter_twin.py                # the 12 CoppeliaSim cases
    python simulation/match2d/clutter_twin.py --bench 60     # seeds 1-60 x 17/30 cm, pinwheel, random start yaw
"""
import argparse
import collections
import math
import multiprocessing as mp

import hunter_bench as hb
from clutter_bench import ClutterTracker
from friday_escapes import CASES
from match2d import Match, MatchConfig
from robot_navigation import hunter as H
from robot_perception import tracking


class FarTracker(ClutterTracker):
    """ClutterTracker with the car's far_min_points 2 beyond 8 m, and a log of the scans that hide the Evader."""

    def blobs(self, pts):
        out = super().blobs(pts)
        groups, cur = [], []
        for p in pts:
            if cur and math.dist(p[:2], cur[-1][:2]) > max(.12, 3. * p[2] * self.step):
                groups.append(cur)
                cur = []
            cur.append(p)
        groups.append(cur)
        for g in groups:
            if len(g) == 2 and (g[0][2] + g[1][2]) / 2 > 8.:
                out.append(dict(tracking.shape([p[:2] for p in g]), label=g[0][3]))
        return out

    def observe(self, now, me, other, posts, blocks, include_blocks):
        raw, kept = self.real_raw, self.real_kept
        out = super().observe(now, me, other, posts, blocks, include_blocks)
        if self.real_raw > raw and self.real_kept == kept:
            self.hidden.append(round(now, 2))
        return out


def one(job):
    seed, opp, layout, yaw, spawn, cf = job
    cfg = MatchConfig(seed=seed, lidar_range=12., n_blocks=4, hunter_sees_blocks=True, evader_model=opp,
                      block_layout=layout, hunter_spawn_yaw=yaw, hunter_spawn_s=spawn)
    cfg.hunter.max_speed = 1.
    m = Match(cfg, hunter_factory=lambda car: H.Hunter(length=car.length, width=car.width))
    old = m.trackers['hunter']
    tr = FarTracker(old.rng, cfg, cfg.hunter, m.posts, range_m=old.range, fov_deg=old.fov_deg, see_over=old.see_over)
    tr.hidden = []
    m.trackers['hunter'] = tr.setup(seed, 0, 114., 'car', {} if cf else None)
    result = m.run()
    return dict(result=result, t=round(m.t, 2), discovered=m.discovered, raw=tr.real_raw, kept=tr.real_kept, hidden=tr.hidden)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bench', type=int, default=0)
    ap.add_argument('--spawn-s', type=float, default=67.)
    ap.add_argument('--processes', type=int, default=7)
    a = ap.parse_args()
    cases = [(s, o, 'pinwheel', None) for s in range(1, a.bench + 1) for o in ('friday17', 'friday30')] if a.bench else \
        [(s, o, la, y) for s, la, y in CASES for o in ('friday17', 'friday30')]
    jobs = [(*c, a.spawn_s, cf) for cf in (False, True) for c in cases]
    with mp.Pool(a.processes) as pool:
        rows = pool.map(one, jobs, chunksize=1)
    off, on = rows[:len(cases)], rows[len(cases):]
    for name, rs in (('filter off', off), ('filter on', on)):
        print(f"{name}: {sum(hb.hunter_won(r['result']) for r in rs)}/{len(rs)} wins  Evader kept "
              f"{sum(r['kept'] for r in rs)}/{sum(r['raw'] for r in rs)} scans  {dict(collections.Counter(r['result'] for r in rs))}")
    same = sum((p['result'], p['t']) == (q['result'], q['t']) for p, q in zip(off, on))
    print(f'identical result and end time: {same}/{len(cases)}')
    for c, p, q in zip(cases, off, on):
        if not a.bench or q['hidden'] or p['result'] != q['result']:
            print(f"  seed {c[0]:3d} {c[1]}  off {p['result']} {p['t']}  on {q['result']} {q['t']}  discovered "
                  f"{p['discovered']}/{q['discovered']}  hidden scans {len(q['hidden'])} {q['hidden'][:8]}")


if __name__ == '__main__':
    main()
