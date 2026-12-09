"""Event 3: our Evader's FLEE with a dumb Hunter PARKED in its path (worker 55, 2026-12-09).

Real Evader (typical v10 settings, FLEE 1.5 / else 1.0) on the pinwheel field. The opponent Hunter never moves or
beeps. Placement:
  origin   : it stays where it spawns (the centre, 60 s), random heading
  route:D  : it waits at the origin, then the moment our FLEE starts it is put on our escape route D m ahead,
             broadside to it (a robot that stopped in our way)
Drive:
  standin  : match2d's GoalFollower (what the benches use; contact -> back up 0.5 m and replan)
  car      : the real goal_follower.Follower (controller:=simple) with event_node's re-send (1 s), plus base_node's
             SafetyReflex (grass table) on simulated C1 scans of posts, blocks and the Hunter; braking 5 m/s^2
Deadlock = our car standing still (|v| < 0.03) in FLEE for > 15 s.

    python simulation/match2d/parked_hunter.py --seeds 40 --place origin,route:2.5,route:4 --drive standin,car --workers 4 [--tree=DIR]
"""
import argparse
import collections
import math
import multiprocessing as mp
import random
import sys
from pathlib import Path

TREE = Path(next((a.split('=', 1)[1] for a in sys.argv if a.startswith('--tree=')),
                 str(Path(__file__).resolve().parents[2])))   # --tree=DIR: another checkout (scratch)
for p in ('simulation/match2d', 'ros2_ws/src/robot_navigation', 'ros2_ws/src/robot_hardware',
          'ros2_ws/src/robot_perception'):
    sys.path.insert(0, str(TREE / p))

import match2d  # noqa: E402
from match2d import Car, Match, opponent_config, wrap  # noqa: E402
from robot_navigation.event_common import Decision  # noqa: E402
from robot_navigation.goal_follower import Follower, FollowerConfig  # noqa: E402
from robot_hardware.safety import SafetyReflex  # noqa: E402
from robot_perception.post_fit import simulate_scan  # noqa: E402
from evader_bench import V10, V10_ALL  # noqa: E402
from rules_experiments import PER, SWEEP_STYLES, sweep_points  # noqa: E402
from scorecard import evader_kwargs_for, v6_layout  # noqa: E402

STALL_S = 15.


class ParkedHunter:
    """Never moves, never beeps."""
    state = 'PARKED'

    def tick(self, o):
        return Decision('PARKED', velocity=(0., 0.))


class BrakeCar(Car):
    """Ackermann car that brakes at 5 m/s^2 (J7 grass coast 1.51 m/s -> 0.23 m) and accelerates at cfg.accel."""

    def step(self, target_v, curvature, dt, target_w=None):
        braking = abs(target_v) < abs(self.v) and (target_v == 0 or math.copysign(1, target_v) == math.copysign(1, self.v))
        if braking:
            dv = max(-5. * dt, min(5. * dt, target_v - self.v))
            self.v += dv - max(-self.cfg.accel * dt, min(self.cfg.accel * dt, target_v - self.v))
        super().step(target_v, curvature, dt, target_w)


class CarNav:
    """event_node + goal_follower (controller:=simple) + base_node SafetyReflex for our Evader."""

    def __init__(self, m, follower_kw=None):
        self.m = m
        self.f = Follower(FollowerConfig(**{'max_speed': 1.5, **(follower_kw or {})}), list(m.obstacles))
        self.reflex_stop = False   # last tick the reflex cut a forward command to a stop (base_node safety_stop)
        self.want = None
        self.sent = None
        self.sent_t = -math.inf
        self.reverse_left = 0.     # match2d's contact recovery writes these; the real stack has no such thing
        self.path = []
        self.reflex = SafetyReflex(dict(x=.1397, y=0., yaw=0., roll=False), 'grass')
        self.next_scan = 0.
        self.scans = []
        self.rng = random.Random(f'parked/{m.cfg.seed}')
        self.aborts = collections.Counter()
        self.safety_stop_s = 0.

    def set_goal(self, g):
        self.want = None if g is None else (g[0], g[1], g[2] if len(g) > 2 else None)
        if g is None and self.sent is not None:
            self.f.clear()
            self.sent = None

    def _send(self, t):
        self.f.set_goal(self.want)
        self.sent, self.sent_t = self.want, t

    def command(self, pose, v, limit, obstacles):
        t, m = self.m.t, self.m
        if self.want is None:
            return 0., 0.
        moved = self.sent is None or math.hypot(self.want[0] - self.sent[0], self.want[1] - self.sent[1]) > .05 or (
            self.want[2] is not None and self.sent[2] is not None and abs(wrap(self.want[2] - self.sent[2])) > .05)
        if moved and t - self.sent_t >= 1.:
            self._send(t)
        if hasattr(self.f, 'note_blocked'):   # blocked_detour_s follower (scratch candidate)
            self.f.note_blocked(t, self.reflex.clear_distance if self.reflex_stop else None)
        out_v, k, state = self.f.command(pose, v, limit or 1., t)
        if state == 'SUCCEEDED' or state.startswith('ABORTED'):
            if state.startswith('ABORTED') and self.f.state != getattr(self, '_last', None):
                self.aborts[state] += 1
            if t - self.sent_t >= 1.:
                self._send(t)
        self._last = self.f.state
        # base_node LiDAR reflex on the forward command
        if t + 1e-9 >= self.next_scan:
            self.next_scan = t + .1
            boxes = [b for b in m.obstacles if math.hypot(b[0] - pose[0], b[1] - pose[1]) < 3.]
            if m.hunter.active:
                h = m.hunter
                boxes.append((*h.pose, h.cfg.length, h.cfg.width))
            ang, rng = simulate_scan(pose, boxes, self.rng, lidar_x=.1397, noise_m=.015)
            self.scans.append((t + .1, ang, rng))
        while self.scans and self.scans[0][0] <= t + 1e-9:
            at, ang, rng = self.scans.pop(0)
            self.reflex.update_scan(at, [float(r) for r in rng], float(ang[0]), float(ang[1] - ang[0]), range_min=.05)
        self.reflex_stop = False
        if out_v > 0:
            lim = self.reflex.speed_limit(t, out_v)
            if out_v > lim:
                if lim < .05:
                    self.safety_stop_s += m.cfg.dt
                    self.reflex_stop = True
                out_v = lim
        return out_v, k


class ParkedMatch(Match):
    def __init__(self, cfg, place, drive, follower_kw=None):
        super().__init__(cfg, hunter_factory=lambda car: ParkedHunter())
        self.place, self.drive = place, drive
        self.evader.__class__ = BrakeCar
        if drive == 'car':
            self.nav['evader'] = CarNav(self, follower_kw)
        self.placed_at = None
        self.flee_t = None
        self.stall = None
        self.stalls = []
        self.hunter_contacts = 0

    def step(self):
        r = super().step()
        ev = self.evader_sm
        if self.flee_t is None and ev.state == 'FLEE':
            self.flee_t = self.t
        if self.place.startswith('route') and self.placed_at is None and ev.state == 'FLEE' and ev.route and self.hunter.active:
            self._place_on_route(float(self.place.split(':')[1]))
        if ev.state == 'FLEE' and abs(self.evader.v) < .03:
            if self.stall is None:
                self.stall = [self.t, self.state['evader']]
        elif self.stall is not None:
            self.stalls.append((round(self.stall[0], 1), round(self.t - self.stall[0], 1), self.stall[1]))
            self.stall = None
        return r

    def _place_on_route(self, dist):
        pts = [self.evader.pose[:2]] + [tuple(q[:2]) for q in self.evader_sm.route]
        left = dist
        for a, b in zip(pts, pts[1:]):
            seg = math.hypot(b[0] - a[0], b[1] - a[1])
            if seg >= left and seg > 1e-6:
                u = ((b[0] - a[0]) / seg, (b[1] - a[1]) / seg)
                x, y = a[0] + u[0] * left, a[1] + u[1] * left
                self.hunter.pose = (x, y, wrap(math.atan2(u[1], u[0]) + math.pi / 2))
                self.hunter.v = 0.
                self.placed_at = (round(self.t, 2), round(x, 2), round(y, 2))
                self.log(f'test: Hunter parked on our route {dist} m ahead at ({x:.2f}, {y:.2f})')
                return
            left -= seg
        self.placed_at = ('route too short', round(self.t, 2))

    def summary(self):
        if self.stall is not None:
            self.stalls.append((round(self.stall[0], 1), round(self.t - self.stall[0], 1), self.stall[1]))
        worst = max(self.stalls, key=lambda s: s[1], default=(None, 0., None))
        nav = self.nav['evader']
        return dict(seed=self.cfg.seed, place=self.place, drive=self.drive, result=self.result, t=round(self.t, 1),
                    flee_t=self.flee_t, placed=self.placed_at, longest_stall=worst,
                    deadlock=worst[1] > STALL_S, contacts=self.contacts_by.get('evader', 0),
                    aborts=dict(getattr(nav, 'aborts', {})), safety_stop_s=round(getattr(nav, 'safety_stop_s', 0.), 1),
                    flee_reason=(self.evader_sm.flee_reason or '-'))


def one(args):
    seed, place, drive, fkw = (*args, None)[:4]
    style = SWEEP_STYLES[seed % len(SWEEP_STYLES)]
    _, n_blocks = v6_layout(seed)
    from match2d import announced_blocks
    _, blocks = announced_blocks('pinwheel', seed)
    match2d.hunter_search_points = lambda st, rng: sweep_points(st, rng, blocks)
    kw = {**V10_ALL, **V10[('typical', False)], 'hide_pick': 'random', 'hide_seed': seed * 7919}
    ekw = evader_kwargs_for('typical', kw, PER)
    cfg = opponent_config('typical', seed=seed, hunter_style=style, n_blocks=n_blocks, block_layout='pinwheel',
                          hunter_spawn_yaw=None, evader_kwargs=ekw,
                          evader=match2d.CarConfig(max_speed=1.5), evader_default_speed_limit=1.0)
    m = ParkedMatch(cfg, place, drive, fkw)
    hx, hy = m.evader_sm.hide
    m.evader.pose = (*m.evader.pose[:2], wrap(math.atan2(hy, hx) + math.pi))
    m.run()
    s = m.summary()
    s['events'] = [e for e in m.events if 'FLEE' in e[1] or 'test:' in e[1] or 'RESULT' in e[1]][:12]
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=10)
    ap.add_argument('--first-seed', type=int, default=0)
    ap.add_argument('--place', default='origin,route:2.5,route:4')
    ap.add_argument('--drive', default='standin,car')
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--tree', default=None)
    ap.add_argument('--follower', action='append', default=[], help='FollowerConfig override for drive car, k=v')
    ap.add_argument('-v', action='store_true')
    a = ap.parse_args()
    fkw = {k: float(v) for k, v in (x.split('=', 1) for x in a.follower)}
    jobs = [(s, p, d, fkw) for p in a.place.split(',') for d in a.drive.split(',')
            for s in range(a.first_seed, a.first_seed + a.seeds)]
    if a.workers > 1 and len(jobs) > 1:
        with mp.Pool(a.workers) as pool:
            rows = pool.map(one, jobs, chunksize=1)
    else:
        rows = [one(j) for j in jobs]
    for p in a.place.split(','):
        for d in a.drive.split(','):
            rs = [r for r in rows if r['place'] == p and r['drive'] == d]
            n = len(rs)
            res = collections.Counter(r['result'] for r in rs)
            print(f"{p:10s} {d:8s} extracted {res.get('evader_wins_extracted', 0)}/{n}  deadlock>15s "
                  f"{sum(r['deadlock'] for r in rs)}/{n}  contacts {sum(r['contacts'] > 0 for r in rs)} runs  "
                  f"aborts {sum(sum(r['aborts'].values()) for r in rs)}  results {dict(res)}")
            for r in rs:
                if a.v or r['deadlock'] or not r['result'].startswith('evader_wins'):
                    print(f"    seed {r['seed']:3d} {r['result']:28s} t {r['t']:6.1f} flee {r['flee_t']} placed {r['placed']} "
                          f"stall {r['longest_stall']} contacts {r['contacts']} aborts {r['aborts']} "
                          f"safety {r['safety_stop_s']} s  {r['flee_reason'][:40]}")
                    if a.v:
                        for e in r['events']:
                            print('        ', e)


if __name__ == '__main__':
    main()
