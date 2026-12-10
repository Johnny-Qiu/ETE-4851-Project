"""Hunter vs ground clutter (J30, 2026-12-09): match2d with false blobs fed to the Hunter's LiDAR tracker.

    python simulation/match2d/clutter_bench.py --seeds 20 --opponent v10,ours "default" "default@target_hold_s=2"

Variant = Hunter attribute overrides after '@' (as hunter_bench); append '+cf' for robot_perception ClutterFilter
('+cf:keep_s=2:mark_s=1' sets its arguments).
Clutter (--clutter N blobs, 0 = flat field): a band of N neighbouring slots across --sector deg in front of the car,
3-7 m out, its range a smooth random curve, as in the J30 snapshot. A slot re-draws its place every 0.1-2 s and
returns in 70 % of scans. 'car' clutter rides with the car (scan plane meeting level grass), 'map' clutter is the
bumps fixed on the field that are in front of us. The shapes are a guess from one snapshot: no driving scan exists.
"""
import argparse
import collections
import itertools
import math
import multiprocessing as mp
import random
import time

import hunter_bench as hb
import match2d
from match2d import Match, MatchConfig
from robot_navigation import hunter as H
from robot_navigation.event_common import Track
from robot_perception.tracking import ClutterFilter


class ClutterTracker(match2d.ScanTracker):
    def setup(self, seed, n, sector_deg, kind, filtered):
        self.crng = random.Random(seed * 31 + 7)
        self.n, self.sector, self.kind = n, math.radians(sector_deg), kind
        self.filter = None if filtered is None else ClutterFilter(**filtered)
        self.slots = {}
        self.phase = [self.crng.uniform(0, 2 * math.pi) for _ in range(3)]
        # map clutter: groups of 3-5 bumps 0.5-1 m apart all over the field
        self.bumps = []
        if kind == 'map':
            for _ in range(60):
                cx, cy = self.crng.uniform(-14, 14), self.crng.uniform(-14, 14)
                self.bumps += [(cx + self.crng.uniform(-1, 1), cy + self.crng.uniform(-1, 1))
                               for _ in range(self.crng.randint(3, 5))]
        self.false_visible = self.real_raw = self.real_kept = self.scans = 0
        return self

    def false_blobs(self, now, pose):
        r, out, places = self.crng, [], []
        if self.kind == 'map':
            for x, y in self.bumps:
                d = math.hypot(x - pose[0], y - pose[1])
                a = math.remainder(math.atan2(y - pose[1], x - pose[0]) - pose[2], 2 * math.pi)
                if 2.5 < d < 7. and abs(a) < self.sector / 2:
                    places.append((x, y))
            r.shuffle(places)
            places = places[:self.n]
        else:
            for i in range(self.n):
                if i not in self.slots or now > self.slots[i][0]:
                    f = (i + r.uniform(.2, .8)) / self.n - .5
                    rng = 4.8 + 1.5 * math.sin(3 * f + self.phase[0] + .1 * now) + r.gauss(0, .3)
                    self.slots[i] = (now + r.uniform(.1, 2.), f * self.sector, max(3., min(7., rng)))
                _, a, d = self.slots[i]
                places.append((pose[0] + d * math.cos(pose[2] + a), pose[1] + d * math.sin(pose[2] + a)))
        for x, y in places:
            if r.random() < .7:
                out.append(dict(x=x + r.gauss(0, .04), y=y + r.gauss(0, .04), yaw=r.uniform(-1.5, 1.5),
                                length=r.uniform(.13, .6), width=.06, n=4, label='clutter'))
        return out

    def observe(self, now, me, other, posts, blocks, include_blocks):
        if now + 1e-9 < self.next_scan:
            return self.tracks
        self.next_scan = now + 1. / self.cfg.lidar_hz
        objects = [(p, 'post') for p in posts] + [(b, 'block') for b in blocks]
        if other.active:
            objects.append(((*other.pose, other.cfg.length, other.cfg.width), 'car'))
        pts = self.scan(me.pose, objects)
        self.points = [(p[0], p[1], p[3]) for p in pts]
        self.tracker.update(now, self.blobs(pts) + (self.false_blobs(now, me.pose) if self.n else []))
        label = {tr.id: tr.blob.get('label') for tr in self.tracker.tracks}
        raw = self.tracker.outputs()
        # As on the car the filter runs before anyone knows which tracks are blocks.
        out = raw if self.filter is None else self.filter.filter(now, raw)
        self.scans += 1
        self.false_visible += sum(label[d['id']] == 'clutter' for d in out)
        self.real_raw += any(label[d['id']] == 'car' for d in raw)
        self.real_kept += any(label[d['id']] == 'car' for d in out)
        self.tracks = []
        for d in out:
            d = dict(d)
            if label[d['id']] == 'post':
                d['known_post'] = True
            if label[d['id']] == 'block':
                if not include_blocks:
                    continue
                d['grey_block'] = True
            self.tracks.append(Track(**d))
        return self.tracks


def one(job):
    seed, name, opponent, n, sector, kind, hspeed = job
    spec, cf, opts = name.partition('+cf')
    fkw = {k: float(v) for k, v in (p.split('=') for p in opts.split(':') if p)} if cf else None
    sets = {k: float(v) for k, v in (p.split('=') for p in spec.partition('@')[2].split(',') if p)}

    def factory(car):
        h = H.Hunter(length=car.length, width=car.width)
        for k, v in sets.items():
            if not hasattr(h, k):
                raise AttributeError(k)
            setattr(h, k, v)
        return h
    ekw = {}
    if opponent in hb.V10_OPPONENTS:
        from robot_navigation.evader import EVADER_PROFILES
        ekw = dict(EVADER_PROFILES['typical'], hide_seed=seed * 7919 + 4)
    cfg = MatchConfig(seed=seed, lidar_range=12., n_blocks=4, hunter_sees_blocks=True, evader_kwargs=ekw,
                      evader_model={'v10': 'ours', 'v10diff': 'diff'}.get(opponent, opponent), block_layout='pinwheel',
                      hunter_spawn_yaw=None)
    cfg.hunter.max_speed = hspeed
    m = Match(cfg, hunter_factory=factory)
    old = m.trackers['hunter']
    tr = ClutterTracker(old.rng, cfg, cfg.hunter, m.posts, range_m=old.range, fov_deg=old.fov_deg, see_over=old.see_over)
    m.trackers['hunter'] = tr.setup(seed, n, sector, kind, fkw)
    goals = []
    inner = m._strategy

    def strategy(who, car, sm, other):
        d = inner(who, car, sm, other)
        if who == 'hunter' and d.goal is not None and (not goals or goals[-1] != d.goal):
            goals.append(d.goal)
        return d
    m._strategy = strategy
    result = m.run()
    s = max(1, tr.scans)
    return (name, opponent, seed, result, len(goals) / max(1., m.t - 63.), tr.false_visible / s, tr.real_raw, tr.real_kept)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('variants', nargs='+')
    ap.add_argument('--seeds', type=int, default=20)
    ap.add_argument('--first-seed', type=int, default=5000)
    ap.add_argument('--opponent', default='v10,ours,diff')
    ap.add_argument('--clutter', type=int, default=12)
    ap.add_argument('--sector', type=float, default=114.)
    ap.add_argument('--kind', default='car', choices=('car', 'map'))
    ap.add_argument('--hunter-speed', type=float, default=1.2)
    ap.add_argument('--processes', type=int, default=7)
    a = ap.parse_args()
    opps = hb.LEAGUE if a.opponent == 'league' else a.opponent.split(',')
    jobs = [(s, v, o, a.clutter, a.sector, a.kind, a.hunter_speed) for v, o, s in
            itertools.product(a.variants, opps, range(a.first_seed, a.first_seed + a.seeds))]
    t0 = time.time()
    with mp.Pool(a.processes) as pool:
        rows = pool.map(one, jobs, chunksize=2)
    base = {(r[1], r[2]): hb.hunter_won(r[3]) for r in rows if r[0] == a.variants[0]}
    print(f'clutter {a.clutter} {a.kind}, {a.seeds} seeds from {a.first_seed}, Hunter {a.hunter_speed} m/s')
    for v in a.variants:
        rs = [r for r in rows if r[0] == v]
        won = {(r[1], r[2]): hb.hunter_won(r[3]) for r in rs}
        up, down = sum(won[k] and not base[k] for k in won), sum(base[k] and not won[k] for k in won)
        k, n = min(up, down), up + down
        p = min(1., 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n) if n else 1.
        per = '  '.join(f"{o} {sum(won[o, r[2]] for r in rs if r[1] == o)}" for o in opps)
        print(f'{v:60s} {sum(won.values()):3d}/{len(won)}  +{up} -{down} p {p:.3f}  goals/s {sum(r[4] for r in rs) / len(rs):.2f}  '
              f'false/scan {sum(r[5] for r in rs) / len(rs):.2f}  car kept {sum(r[7] for r in rs)}/{sum(r[6] for r in rs)}  | {per}')
        print('      ' + ', '.join(f'{x} {c}' for x, c in collections.Counter(r[3] for r in rs).most_common(6)))
    print(f'{time.time() - t0:.0f} s')


if __name__ == '__main__':
    main()
