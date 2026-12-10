"""Paired trader2d bench of the Trader crossing guard (trader.py cross_yield, default off) on realcar `fri` + traffic.

    python bench.py --workers 4 --seeds 0-39,100-139 --out results.json       (about 40 s per heat and core)
    python bench.py --summary results.json

Sets:  traffic = the two scripted traders (do no harm);  crosser = the same + one robot that crosses our path.
The crosser is aimed with a first off run of the same seed: a time on a routed leg when we drive > 0.6 m/s, our pose
there, then a path through it at 60-120 deg, 0.5-1.0 m/s, +-0.5 s early/late. It never reacts. Its path keeps 0.5 m from
posts and blocks. Kind by seed % 4: 0, 1 straight; 2 curve (0.3-0.6 rad/m within 3 m of the meeting point); 3 stop (halts
0.9 m before to 0.3 m past the meeting point for 5 s, then drives on). Same timetable in every arm, so the arms are paired until the guard first acts.
Arms:  off, cross. Both: Friday line without crab (fri, wait_clear 3.0, blocked_close 0.1).
The guard gets tracker-like tracks, not the truth: +-125 deg field of view (SHARED_NOTES 06:10: 230-270 deg), 0.2 s old,
velocity noise 0.15 m/s, 10 % dropped frames, from its own random stream. The rest of the Trader sees what it saw before.
fault = a contact while WE moved at more than 0.1 m/s (Johnny 06:10: stopped = not at fault).
"""
import argparse, json, math, multiprocessing as mp, random, sys
from dataclasses import replace
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'simulation' / 'trader2d'))
import realcar  # noqa: E402
import trader2d  # noqa: E402
from robot_navigation.event_common import corners, exterior_gap, wrap  # noqa: E402
from trader_traffic import SIZE  # noqa: E402

ARMS = ('off', 'cross')
FOV = math.radians(125)


class Run(realcar.RealCarRun):
    def __init__(self, seed, arm, crosser=None):
        super().__init__(trader2d.TraderConfig(seed=seed, blocks='proposal', traffic=True,
                                               trader_kwargs=dict(cross_yield=arm != 'off', wait_clear_m=3., blocked_close=.1)),
                         realcar.MODES['fri'])
        if crosser:
            self.traders = self.traders + [crosser]
        self.path, self.hits, self.touching = [], [], set()
        self.grng = random.Random(f'cross_guard/{seed}')
        self.noise, self.hist, self.held = {}, [], []
        guard = self.core.cross_guard
        if arm != 'off':
            self.core.cross_guard = lambda o, d: guard(replace(o, tracks=self.tracker(o)), d)

    def tracker(self, o):
        cur = {t.id: t for t in o.tracks if abs(wrap(math.atan2(t.y - o.pose[1], t.x - o.pose[0]) - o.pose[2])) < FOV}
        self.hist.append((self.t, cur))
        while len(self.hist) > 2 and self.hist[1][0] <= self.t - .2:
            self.hist.pop(0)
        if self.grng.random() >= .10:
            self.held, f = [], math.exp(-self.cfg.dt / .5)
            for k, t in self.hist[0][1].items():
                n = [a * f + self.grng.gauss(0, .15) * math.sqrt(1 - f * f) for a in self.noise.get(k, (0., 0.))]
                self.noise[k] = n
                self.held.append(replace(t, x=t.x + t.vx * .2, y=t.y + t.vy * .2, vx=t.vx + n[0], vy=t.vy + n[1]))
        return self.held

    def step(self):
        ok = super().step()
        x, y, yaw = self.car.pose
        self.path.append((self.t, x, y, yaw, self.car.v, self.state))
        fp = self.car.footprint()
        for o in self.others:
            if exterior_gap(fp, trader2d.box_corners(o[:5])) <= 0:
                if o[5].id not in self.touching:
                    b = math.degrees(wrap(math.atan2(o[1] - y, o[0] - x) - yaw))
                    a = math.degrees(wrap(math.atan2(o[5].vy, o[5].vx) - yaw)) if math.hypot(o[5].vx, o[5].vy) > .05 else None
                    self.hits.append(dict(t=round(self.t, 2), id=o[5].id, state=self.state, our_v=round(self.car.v, 2),
                                          bearing=round(b), angle=None if a is None else round(a)))
                self.touching.add(o[5].id)
            else:
                self.touching.discard(o[5].id)
        return ok


STEP = .1


def path_points(x, y, h, bend):
    """Poses every STEP m from 6 m before (x, y, h) to 4 m after it; curvature `bend` within 3 m of it, else straight."""
    def walk(n, sign):
        px, py, a, out = x, y, h, []
        for i in range(n):
            k = bend if i * STEP < 3 else 0.
            m = a + sign * k * STEP / 2
            px, py, a = px + sign * STEP * math.cos(m), py + sign * STEP * math.sin(m), a + sign * k * STEP
            out.append((px, py, a))
        return out
    return walk(60, -1)[::-1] + [(x, y, h)] + walk(40, 1)


def aim(seed, path):
    """The crosser's timetable, or None when no clear crossing is found."""
    rng = random.Random(f'crosser/{seed}')
    kind = ('straight', 'straight', 'curve', 'stop')[seed % 4]
    boxes = [b for p in trader2d.POSTS for b in trader2d.post_boxes(p)] + trader2d.event4_blocks('proposal')
    legs = [p for p in path if p[0] > 8 and p[4] > .6 and (p[5] or '').startswith(('GO_TO_POST', 'EXIT'))]
    for _ in range(400):
        t, x, y, yaw, v, _s = rng.choice(legs)
        h = yaw + rng.choice((-1, 1)) * math.radians(rng.uniform(60, 120))
        speed, late = rng.uniform(.5, 1.), rng.uniform(-.5, .5)
        bend = rng.choice((-1, 1)) * rng.uniform(.3, .6) if kind == 'curve' else 0.
        pts = path_points(x, y, h, bend)
        if any(max(abs(a), abs(b)) > trader2d.BOUND - .3 for a, b, _ in pts):
            continue
        if any(exterior_gap(corners(q, SIZE['length_m'], SIZE['width_m']), trader2d.box_corners(box)) < .5
               for q in pts for box in boxes if math.hypot(q[0] - box[0], q[1] - box[1]) < 2):
            continue
        t0 = t + late - 6 / speed
        if t0 < 1:
            continue
        frames = [[t0 + i * STEP / speed, *q] for i, q in enumerate(pts)]
        if kind == 'stop':
            i = round((6 + rng.uniform(-.9, .3)) / STEP)
            frames = frames[:i + 1] + [[f[0] + 5., *f[1:]] for f in frames[i:]]
        return dict(id='crosser', kind=kind, keyframes=frames, speed_mps=speed, **SIZE)
    return None


def heat(seed, arm, set_, crosser=None):
    r = Run(seed, arm, crosser)
    s = r.run()
    core = r.core
    return dict(seed=seed, arm=arm, set=set_, kind=crosser and crosser['kind'], trades=s['trades'], by180=sum(t <= 180 for _, t in r.trades), exited=s['exited'],
                time_s=s['time_s'], hits=r.hits, holds=core.cross_holds, timeouts=core.cross_timeouts,
                held_s=round(sum(p[5] == 'CROSS_YIELD' for p in r.path) * r.cfg.dt, 1), own=s['contact_steps']), r


def job(seed):
    rows, off = [], None
    for arm in ARMS:
        row, r = heat(seed, arm, 'traffic')
        rows.append(row)
        off = off or r
    c = aim(seed, off.path)
    if c:
        rows += [heat(seed, arm, 'crosser', c)[0] for arm in ARMS]
    return rows


def side(h):
    return h['angle'] is not None and 30 <= abs(h['angle']) <= 150


def sign_p(a, b):
    x, y = sum(p and not q for p, q in zip(a, b)), sum(q and not p for p, q in zip(a, b))
    n = x + y
    return (1. if not n else min(1., 2 * sum(math.comb(n, i) for i in range(min(x, y) + 1)) / 2 ** n)), x, y


def summary(rows):
    print('p = two-sided sign test on the seeds that differ from off (fixed / new)')
    for set_ in ('traffic', 'crosser'):
        by = {a: {r['seed']: r for r in rows if r['arm'] == a and r['set'] == set_} for a in ARMS}
        seeds = sorted(set.intersection(*(set(by[a]) for a in ARMS)))
        print(f'\n=== {set_}: {len(seeds)} seeds')
        print(f"{'arm':6s} {'4tr+exit':>8s} {'4 by 180':>8s} {'tr<=180':>7s} {'timeout':>7s} {'hit':>4s} {'side':>5s} {'fault':>6s} {'crosser':>7s} {'median s':>8s} {'holds':>6s} {'held s':>7s} {'gave up':>7s}")
        for a in ARMS:
            rs = [by[a][s] for s in seeds]
            off = [by['off'][s] for s in seeds]
            m = dict(hit=lambda r: bool(r['hits']), side=lambda r: any(map(side, r['hits'])),
                     fault=lambda r: any(abs(h['our_v']) > .1 for h in r['hits']),
                     crosser=lambda r: any(h['id'] == 'crosser' for h in r['hits']))
            n = {k: sum(map(f, rs)) for k, f in m.items()}
            print(f"{a:6s} {sum(r['exited'] and r['trades'] == 4 for r in rs):8d} {sum(r['by180'] == 4 for r in rs):8d} {sum(r['by180'] for r in rs):7d} "
                  f"{sum(not r['exited'] for r in rs):7d} {n['hit']:4d} {n['side']:5d} {n['fault']:6d} {n['crosser']:7d} {sorted(r['time_s'] for r in rs)[len(rs) // 2]:8.1f} "
                  f"{sum(r['holds'] for r in rs):6d} {sum(r['held_s'] for r in rs):7.1f} {sum(r['timeouts'] for r in rs):7d}")
            if set_ == 'crosser':
                print('       crosser hit (while we moved) by kind: ' + ', '.join('{} {} ({}) of {}'.format(
                    k, sum(any(h['id'] == 'crosser' for h in r['hits']) for r in rs if r['kind'] == k),
                    sum(any(h['id'] == 'crosser' and abs(h['our_v']) > .1 for h in r['hits']) for r in rs if r['kind'] == k),
                    sum(r['kind'] == k for r in rs)) for k in ('straight', 'curve', 'stop')))
            if a != 'off':
                print('       ' + '  '.join('{} p {:.3f} ({}/{})'.format(k, *sign_p(list(map(f, off)), list(map(f, rs)))) for k, f in m.items()))
                same = [s for s in seeds if not by[a][s]['holds']]
                bad = [s for s in same if any(by[a][s][k] != by['off'][s][k] for k in ('time_s', 'hits', 'trades'))]
                print(f'       pairing check: {len(same)} seeds without a hold, {len(bad)} of them differ from off {bad[:8]}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--seeds', default='0-39,100-139')
    ap.add_argument('--out', default=str(HERE / 'results.json'))
    ap.add_argument('--summary')
    a = ap.parse_args()
    if a.summary:
        summary(json.loads(Path(a.summary).read_text()))
        sys.exit()
    seeds = [s for part in a.seeds.split(',') for s in range(int(part.split('-')[0]), int(part.split('-')[-1]) + 1)]
    rows = []
    with mp.Pool(a.workers) as pool:
        for k, r in enumerate(pool.imap_unordered(job, seeds), 1):
            rows += r
            Path(a.out).write_text(json.dumps(rows))          # partial results survive a stopped job
            print(f'{k}/{len(seeds)} seed {r[0]["seed"]}', flush=True)
    summary(rows)
