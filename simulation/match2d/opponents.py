"""Scripted opponent Evaders for match2d: legal Event 3 strategies that are NOT our evader.py.

The Hunter must not be tuned only against our own Evader (it was tuned against our Hunter, and both share its
assumptions). These are the simpler designs other teams are likely to field. Every opponent draws its own
parameters per seed (hide spot, leave time, speed, drive, reaction distances), so a Hunter has to beat the family,
not one robot.

    blind     hides anywhere (behind cover / in the open / in a far corner), never reacts to the Hunter, leaves on
              a timer and drives the shortest way to the opposite zone, 0.5-1.2 m/s
    bolter    leaves the moment its stationary minute ends (about when the Hunter starts), around the side
    edge      waits, leaves early if it sees the Hunter within its threat radius, runs through the side zone away
              from the Hunter and re-picks that side as it moves
    freezer   stops dead when the Hunter comes within 1.5-3 m (a safety stop), for 2-6 s, then carries on
    juker     swerves 2 m sideways, away from the Hunter, when it closes within 2-3.5 m
    reverser  backs up when the Hunter is close in front of it
    fast      a 1.6-2.0 m/s differential-drive robot running the edge strategy

Interface as evader.Evader: tick(Observation) -> Decision, and the attributes the referee reads (state in
DEPLOY / HIDE / FLEE / DONE, arrive, home, hide, flee_reason).
"""
import json
import math
from pathlib import Path
import random

from robot_navigation.event_common import Decision, distance, inside, wrap, zone
from robot_navigation.evader import _box, _box_corners, _seg_hits_box

LEAGUE = ('blind', 'bolter', 'edge', 'freezer', 'juker', 'reverser', 'fast')
# Twins of the CoppeliaSim Friday scripted Evader (FridayEvader), 17 / 30 cm tall. Not in LEAGUE: they replay the
# CoppeliaSim seeds, so a bench names them on purpose (--opponent friday17,friday30).
FRIDAY = ('friday17', 'friday30')
POSTS_JSON = Path(__file__).resolve().parents[2] / 'ros2_ws/src/robot_navigation/config/event_posts.json'


class ScriptedEvader:
    def __init__(self, covers, rng, hide='cover', leave=(60., 112.), route='direct', react='none', speed=1.,
                 sight_go=False, threat_r=4., react_r=2., react_s=3., car=(.40, .30)):
        self.rng, self.car, self.speed = rng, car, speed
        self.boxes = [_box(c, .45) for c in covers]
        self.route_kind, self.react, self.sight_go = route, react, sight_go
        self.threat_r, self.react_r, self.react_s = threat_r, react_r, react_s
        self.hide, self.hide_yaw = self._pick_hide(hide)
        self.home = zone(self.hide)
        self.leave_after = rng.uniform(*leave)
        self.side = rng.choice((0, 1))
        self.ring_frac, self.ring_r = rng.uniform(.6, 1.), None
        self.state, self.arrive, self.flee_reason = 'DEPLOY', None, None
        self.route, self.last_plan, self.last_hunter = [], -math.inf, None
        self.react_until, self.react_cool, self.react_goal = -math.inf, -math.inf, None

    # ------------------------------------------------------------------ hide spot
    def _ok(self, x, y, yaw):
        fp = _box_corners((x, y, yaw, *self.car))
        if any(not inside(p, .7) for p in fp):
            return False
        if len({(p[0] > 0, p[1] > 0) for p in fp}) != 1 or min(min(abs(p[0]), abs(p[1])) for p in fp) < .3:
            return False
        return not any(_seg_hits_box(fp[i], fp[(i + 1) % 4], b, .3) for b in self.boxes for i in range(4))

    def _pick_hide(self, kind):
        r = self.rng
        sx, sy = r.choice((1, -1)), r.choice((1, -1))
        for _ in range(200):
            if kind == 'cover':
                near = [b for b in self.boxes if b[0] * sx > 0 and b[1] * sy > 0 and math.hypot(b[0], b[1]) > 2]
                if not near:
                    near = [b for b in self.boxes if math.hypot(b[0], b[1]) > 2]
                if not near:
                    kind = 'open'
                    continue
                b = r.choice(near)
                ray = math.atan2(b[1], b[0]) + r.uniform(-.25, .25)
                back = math.hypot(b[3], b[4]) / 2 + r.uniform(.45, .9)
                x, y = b[0] + back * math.cos(ray), b[1] + back * math.sin(ray)
                yaw = ray if r.random() < .5 else ray + math.pi      # drove straight in / turned to face out
            elif kind == 'corner':
                x, y = sx * r.uniform(9., 13.5), sy * r.uniform(9., 13.5)
                yaw = math.atan2(y, x) + r.uniform(-.5, .5)
            else:
                rad, a = r.uniform(3., 12.), r.uniform(.15, math.pi / 2 - .15)
                x, y = sx * rad * math.cos(a), sy * rad * math.sin(a)
                yaw = r.uniform(-math.pi, math.pi)
            yaw = wrap(yaw)
            if self._ok(x, y, yaw):
                return (x, y), yaw
        return (sx * 4., sy * 4.), math.atan2(-sy, -sx)

    # ------------------------------------------------------------------ escape
    def _routes(self, pose):
        """Direct: straight at the opposite zone (the planner goes round obstacles). Edge: around a square ring of
        half-size ring_r (set at the start of the escape), through one side zone, crossing both axes far from the
        centre where the Hunter starts."""
        sx, sy = self.home
        if self.route_kind == 'direct':
            return [[(-sx * 1.5, -sy * 1.5)]]
        R = self.ring_r
        return [[(-sx * 1.5, sy * R), (-sx * R, -sy * 1.5)],
                [(sx * R, -sy * 1.5), (-sx * 1.5, -sy * R)]]

    def _plan(self, pose, hunter_xy):
        routes = self._routes(pose)
        if len(routes) == 1:
            return list(routes[0])
        if hunter_xy is None or self.react != 'reroute':
            return list(routes[self.side])
        # The side whose path stays farthest from the Hunter (sampled along the route).
        def clearance(route):
            pts, prev = [], pose[:2]
            for q in route:
                pts += [(prev[0] + f * (q[0] - prev[0]), prev[1] + f * (q[1] - prev[1])) for f in (.25, .5, .75, 1.)]
                prev = q
            return min(distance(p, hunter_xy) for p in pts)
        self.side = max(range(len(routes)), key=lambda i: clearance(routes[i]))
        return list(routes[self.side])

    # ------------------------------------------------------------------ main tick
    def tick(self, o):
        if o.hit_confirmed:
            return Decision('DONE', velocity=(0., 0.), result='hunter_hit')
        if o.now >= 180:
            return Decision('DONE', velocity=(0., 0.), result='timeout_hunter_wins')
        hunters = [t for t in o.tracks if 0 <= o.now - t.seen < .3 and not t.known_post and not t.grey_block]
        h = min(hunters, key=lambda t: distance(t.xy, o.pose)) if hunters else None
        if h:
            self.last_hunter = (o.now, h)
        dh = distance(h.xy, o.pose) if h else math.inf
        stopped = abs(o.linear_speed_mps) < .03 and abs(o.angular_speed_rps) < .05
        if self.state == 'DEPLOY':
            if distance(o.pose, self.hide) < .3 or o.now >= 50:
                if stopped:
                    self.arrive, self.state = o.now, 'HIDE'
                return Decision('DEPLOY_STOP', velocity=(0., 0.))
            return Decision('DEPLOY', goal=(*self.hide, self.hide_yaw), speed_limit=self.speed)
        if self.state == 'HIDE':
            el = o.now - self.arrive
            # A timer, capped so the escape is still possible by 3:00 (a team would test that much).
            escape = abs(o.pose[0]) + abs(o.pose[1]) + 3.
            leave_at = min(self.arrive + self.leave_after, 175. - escape / self.speed)
            go = None
            if self.react != 'none' and dh < 2.:
                go = 'Hunter within 2 m'
            elif el >= 60. and o.now >= leave_at:
                go = 'timer'
            elif el >= 60. and self.sight_go and dh < self.threat_r:
                go = 'Hunter within %.1f m' % self.threat_r
            if go is None:
                return Decision('HIDE', velocity=(0., 0.))
            self.state, self.flee_reason = 'FLEE', go
            self.ring_r = max(3., min(12., self.ring_frac * max(abs(o.pose[0]), abs(o.pose[1]))))
            self.route, self.last_plan = self._plan(o.pose, h.xy if h else None), o.now
        sx, sy = self.home
        if o.pose[0] * sx < 0 and o.pose[1] * sy < 0:
            return Decision('DONE', velocity=(0., 0.), result='extracted')
        d = self._reaction(o, h, dh)
        if d is not None:
            return d
        # Re-pick the side only while still in the home zone: once in a side zone it is committed.
        if self.react == 'reroute' and h and o.now - self.last_plan >= 1. and zone(o.pose) == self.home:
            self.route, self.last_plan = self._plan(o.pose, h.xy), o.now
        if len(self.route) > 1 and distance(o.pose, self.route[0]) < .6:
            self.route.pop(0)
        q = self.route[0]
        if len(self.route) == 1:   # aim past the crossing
            a = math.atan2(q[1] - o.pose[1], q[0] - o.pose[0])
            return Decision('FLEE', goal=(q[0] + .5 * math.cos(a), q[1] + .5 * math.sin(a), a), speed_limit=self.speed)
        nxt = self.route[1]
        return Decision('FLEE', goal=(*q, math.atan2(nxt[1] - q[1], nxt[0] - q[0])), speed_limit=self.speed)

    def _reaction(self, o, h, dh):
        now = o.now
        if now < self.react_until:
            if self.react == 'freeze' and dh < self.react_r + 1.:
                return Decision('FREEZE', velocity=(0., 0.))
            if self.react == 'juke':
                return Decision('JUKE', goal=self.react_goal, speed_limit=self.speed)
            if self.react == 'reverse':
                return Decision('REVERSE', velocity=(-.4, 0.))
            self.react_until = now
        if h is None or now < self.react_cool or dh >= self.react_r:
            return None
        if self.react == 'freeze':
            self.react_until, self.react_cool = now + self.react_s, now + self.react_s + 2.
            return Decision('FREEZE', velocity=(0., 0.))
        if self.react == 'juke':
            bx, by = (o.pose[0] - h.x) / dh, (o.pose[1] - h.y) / dh
            closing = h.vx * bx + h.vy * by > .3
            if not closing:
                return None
            g = self.route[-1]
            side = max((1, -1), key=lambda s: -s * by * (g[0] - o.pose[0]) + s * bx * (g[1] - o.pose[1]))
            px, py = -side * by, side * bx
            gx, gy = o.pose[0] + 2. * px, o.pose[1] + 2. * py
            self.react_goal = (gx, gy, math.atan2(py, px))
            self.react_until, self.react_cool = now + 1.5, now + 4.
            return Decision('JUKE', goal=self.react_goal, speed_limit=self.speed)
        if self.react == 'reverse':
            ahead = math.cos(math.atan2(h.y - o.pose[1], h.x - o.pose[0]) - o.pose[2]) > .5
            if ahead:
                self.react_until, self.react_cool = now + 1., now + 3.
                return Decision('REVERSE', velocity=(-.4, 0.))
        return None


def league_opponent(name, covers, rng, car_config):
    """(ScriptedEvader, CarConfig) for archetype `name`, parameters drawn from rng. car_config(drive, speed)."""
    r = rng
    u = r.uniform
    kinds = ('cover', 'open', 'corner')
    if name == 'blind':
        kw = dict(hide=r.choice(kinds), leave=(60., 112.), route='direct', react='none', speed=u(.5, 1.2))
    elif name == 'bolter':
        kw = dict(hide=r.choice(('cover', 'corner')), leave=(60.2, 62.), route='edge', react='reroute',
                  sight_go=True, speed=u(.8, 1.2))
    elif name == 'edge':
        kw = dict(hide=r.choice(('cover', 'corner')), leave=(65., 110.), route='edge', react='reroute',
                  sight_go=True, threat_r=u(3., 8.), speed=u(.8, 1.2))
    elif name == 'freezer':
        kw = dict(hide=r.choice(kinds), leave=(60., 110.), route=r.choice(('direct', 'edge')), react='freeze',
                  react_r=u(1.5, 3.), react_s=u(2., 6.), speed=u(.5, 1.2))
    elif name == 'juker':
        kw = dict(hide=r.choice(('cover', 'corner')), leave=(60., 110.), route='direct', react='juke',
                  sight_go=True, react_r=u(2., 3.5), speed=u(.8, 1.2))
    elif name == 'reverser':
        kw = dict(hide=r.choice(kinds), leave=(60., 110.), route=r.choice(('direct', 'edge')), react='reverse',
                  react_r=u(1.2, 2.), speed=u(.5, 1.2))
    elif name == 'fast':
        kw = dict(hide=r.choice(('cover', 'corner')), leave=(62., 105.), route='edge', react='reroute',
                  sight_go=True, threat_r=u(4., 8.), speed=u(1.6, 2.))
    else:
        raise ValueError(name)
    drive = 'diff' if name == 'fast' else r.choice(('ackermann', 'diff'))
    return ScriptedEvader(covers, r, **kw), car_config(drive, kw['speed'])


# ---------------------------------------------------------------------------------------------- Friday twin
def friday_hide_escape(seed):
    """Hide and escape points of the CoppeliaSim Friday scripted Evader for `seed`: the same draw as
    simulation/coppeliasim/runtime/event3_scenarios.friday_scenario (a post, 1.1-2.9 m out behind it from the
    centre; escape 4 m out on the opposite diagonal). test_match2d checks they stay equal."""
    posts = json.loads(POSTS_JSON.read_text())
    rng = random.Random(f'friday-opponent/{seed}')
    post = rng.choice(posts)
    sx, sy = post['outward']
    d = rng.uniform(1.1, 2.9)
    return (post['center'][0] + d * sx, post['center'][1] + d * sy), (-4. * sx, -4. * sy)


class FridayEvader:
    """match2d twin of simulation/coppeliasim/lua/opponent.lua policy 'typical_diff', role evader.

    Drives to its hide (DEPLOY), parks (HIDE); from 1:00 it watches our Hunter (360 deg, the match's LiDAR range,
    over the cover when tall: MatchConfig.evader_tall). It flees straight to its escape point (through the centre)
    when the Hunter has closed on it for 0.35 s (moving > 0.08 m/s within ~37 deg of the line to it), comes within
    1.1 m, or 60 s after it parked. An early flee is the opponent's own discovery (discovered_s), as the
    CoppeliaSim FridayReferee reads first_discovery_s, so the stationary-minute rule does not flag it."""

    def __init__(self, seed, speed=1.):
        self.hide, self.escape = friday_hide_escape(seed)
        self.speed = speed
        self.home = zone(self.hide)
        self.state, self.arrive, self.flee_reason = 'DEPLOY', None, None
        self.discovered_s, self.approach_s, self.last_now = None, 0., None

    def tick(self, o):
        dt = 0. if self.last_now is None else o.now - self.last_now
        self.last_now = o.now
        if o.hit_confirmed:
            return Decision('DONE', velocity=(0., 0.), result='hunter_hit')
        if o.now >= 180:
            return Decision('DONE', velocity=(0., 0.), result='timeout_hunter_wins')
        if self.state == 'DEPLOY':
            stopped = abs(o.linear_speed_mps) < .03 and abs(o.angular_speed_rps) < .05
            if distance(o.pose, self.hide) < .2:
                if stopped:
                    self.arrive, self.state = o.now, 'HIDE'
                return Decision('DEPLOY_STOP', velocity=(0., 0.))
            a = math.atan2(self.hide[1] - o.pose[1], self.hide[0] - o.pose[0])
            return Decision('DEPLOY', goal=(*self.hide, a), speed_limit=self.speed)
        if self.state == 'HIDE':
            hunters = [t for t in o.tracks if 0 <= o.now - t.seen < .3 and not t.known_post and not t.grey_block]
            h = min(hunters, key=lambda t: distance(t.xy, o.pose)) if hunters and o.now >= 60 else None
            go = None
            if h is not None:
                dx, dy = o.pose[0] - h.x, o.pose[1] - h.y
                d, m = math.hypot(dx, dy), math.hypot(h.vx, h.vy)
                self.approach_s = self.approach_s + dt if m > .08 and dx * h.vx + dy * h.vy > .8 * d * m else 0.
                if self.approach_s >= .35 or d < 1.1:
                    go, self.discovered_s = 'Hunter closing at %.1f m' % d, o.now
            else:
                self.approach_s = 0.
            if go is None and o.now >= self.arrive + 60:
                go = 'timer'
            if go is None:
                return Decision('HIDE', velocity=(0., 0.))
            self.state, self.flee_reason = 'FLEE', go
        a = math.atan2(self.escape[1] - o.pose[1], self.escape[0] - o.pose[0])
        return Decision('FLEE', goal=(*self.escape, a), speed_limit=self.speed)

