"""Event 4 Trading Post 2D sim: the real Trader state machine on a field with cinder blocks.

ROS-free and fast (a full heat runs in a few seconds), so Trader changes can be tried over many seeds and block
layouts before a CoppeliaSim run. What is real and what is a stand-in:

- REAL: robot_navigation.trader.TradingPost, built the way event_node.py builds it (departure policy from
  robot_geometry.json + the Nav2 footprint, post order re-planned from the start pose). Its direct velocity
  commands (DOCK, UNDOCK, DEPART_*) drive the car as the bridge would.
- REAL fixture: tags come from simulation_fixtures.oracle_tags (the same oracle the CoppeliaSim runs use), gated by a
  simulated front LiDAR ray (+-0.03 rad, like sim_game_inputs.scan).
- STAND-IN for Nav2 (DockApproach / GridBased + MPPI): match2d.GoalFollower. Shortest collision-free Dubins path
  (R 0.55 m, forward) with via points around obstacles it knows, pure pursuit, 1 m back-off when it parks off the
  goal heading. It knows every post and block, as Nav2's costmap would once the LiDAR has seen them. It does not
  shunt like MPPI near staging, so route-reverse numbers here are optimistic.
- Car: kinematic, footprint from nav2_initial.yaml (0.341 x 0.280 m), grass cap 1.51 m/s, curvature limited to the
  0.3965 m equivalent minimum radius for direct commands. No contact physics: contacts are counted, not resolved.
- Referee: a trade = Trader beep with two wheels inside the pocket for the whole beep (TradingPost.wheels_inside on
  the true pose); finish = one wheel across the boundary in EXIT; contacts = footprint touching a post or block.

Run:  python simulation/trader2d/trader2d.py --seed 0 -v           (one heat, state log)
      python simulation/trader2d/trader2d.py --seeds 20             (summary over seeds)
      python simulation/trader2d/trader2d.py --seeds 20 --blocks none
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for p in (ROOT / 'ros2_ws' / 'src' / 'robot_navigation', ROOT / 'ros2_ws' / 'src' / 'robot_description',
          ROOT / 'simulation' / 'match2d', ROOT / 'simulation' / 'coppeliasim' / 'runtime'):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from match2d import Car, CarConfig, GoalFollower, point_in_box, ray_t  # noqa: E402
from robot_navigation.event_common import BOUND, Observation, corners, distance, exterior_gap  # noqa: E402
from robot_navigation.parameters import render  # noqa: E402
from robot_navigation.simulation_fixtures import keyframe_track, oracle_detectable, oracle_tags, post_rectangles  # noqa: E402
from robot_navigation.trader import TradingPost, plan_posts  # noqa: E402
from robot_navigation.trader_departure import departure_policy  # noqa: E402

CONFIG = ROOT / 'ros2_ws' / 'src' / 'robot_navigation' / 'config'
GEOMETRY = json.loads((ROOT / 'johnny' / 'config' / 'robot_geometry.json').read_text())
MOUNT = json.loads((ROOT / 'johnny' / 'config' / 'lidar_mount.json').read_text())
CAMERA = json.loads((ROOT / 'johnny' / 'config' / 'camera_geometry.json').read_text())
POSTS = json.loads((CONFIG / 'event_posts.json').read_text())
GRASS_MAX_MPS = 1.51          # measured full-throttle grass speed (robot_geometry.json drive_calibration)
TAG_RANGE_M = 1.5             # tag_fixture_range_m in the CoppeliaSim scenarios


def footprint_size():
    cad = json.loads((ROOT / 'ros2_ws' / 'src' / 'robot_description' / 'meshes' / 'cad_manifest.json').read_text())
    params = render((CONFIG / 'nav2_initial.yaml').read_text(), GEOMETRY, cad)
    fp = json.loads(params['local_costmap']['local_costmap']['ros__parameters']['footprint'])
    return 2 * max(abs(p[0]) for p in fp), 2 * max(abs(p[1]) for p in fp)


SIZE = footprint_size()
POLICY = departure_policy(GEOMETRY, SIZE, POSTS)
MIN_RADIUS = POLICY['turn_radius_m']


def post_boxes(post):
    """The U post as three boxes (cx, cy, yaw, length, width): back wall + two arms (as simulation_fixtures)."""
    nx, ny = post['outward']
    ox, oy = post['opening']
    depth, width = post['pocket_depth_m'], post['pocket_width_m']
    back = post['depth_m'] - depth
    arm = (post['width_m'] - width) / 2
    out = [(ox - nx * (depth + back / 2), oy - ny * (depth + back / 2), post['yaw'], back, post['width_m'])]
    for sign in (-1, 1):
        side = sign * (width / 2 + arm / 2)
        out.append((ox - nx * depth / 2 - ny * side, oy - ny * depth / 2 + nx * side, post['yaw'], depth, arm))
    return out


def lane_gap(xy, post, lane_m=1.0):
    """Distance from a point to the docking lane: the segment from the post opening to lane_m past staging."""
    ox, oy = post['opening']
    nx, ny = post['outward']
    s = max(0., min(distance(post['opening'], post['staging']) + lane_m, (xy[0] - ox) * nx + (xy[1] - oy) * ny))
    return distance(xy, (ox + nx * s, oy + ny * s))


def loop_blocks(seed, n=4, min_opening_m=1.2, lane_clear_m=.75):
    """STRESS layout, not a rule: n blocks at random on the band the post-to-post loop drives through (0-3 m
    outside the inner square), random yaw, each >= 1.5 m from the others. Each block keeps min_opening_m from every
    post opening and its centre lane_clear_m from the docking lane (opening to 1 m past staging): a block there makes
    the post undockable, which is a blocked post (rules pending), not a route problem. The 2 m prestage waypoint is
    NOT protected. Tests the Trader's own manoeuvres near blocks; the proposal layout never comes close."""
    rng = random.Random(f'loop_blocks/{seed}')
    out = []
    while len(out) < n:
        side = rng.randrange(4)
        along, off = rng.uniform(-10., 10.), 7.76 + rng.uniform(0., 3.)
        x, y = [(off, along), (along, off), (-off, along), (along, -off)][side]
        if any(distance((x, y), p['opening']) < min_opening_m or lane_gap((x, y), p) < lane_clear_m for p in POSTS):
            continue
        if any(distance((x, y), b[:2]) < 1.5 for b in out) or max(abs(x), abs(y)) > BOUND - 1.:
            continue
        out.append((x, y, rng.uniform(0, math.pi), .4064, .2032))
    return out


def event4_blocks(layout='proposal', seed=0):
    """Cinder blocks (cx, cy, yaw, length, width) from config/event4_blocks.json; 'none' = empty field;
    'loop' = the random stress layout loop_blocks(seed). A named layout takes `@` transforms (2026-12-09 block-risk
    sweep: what if the organisers' blocks are not the proposal): `proposal@in2` = every block 2 m nearer the centre,
    `proposal@rot45` = every block rotated 45 deg about the centre (position and long side), chained left to right."""
    if layout in (None, 'none'):
        return []
    if layout == 'loop':
        return loop_blocks(seed)
    name, *transforms = layout.split('@')
    cfg = json.loads((CONFIG / 'event4_blocks.json').read_text())
    size = cfg['block_size_m']
    out = [(b['x'], b['y'], b['yaw_rad'], size['length'], size['width']) for b in cfg['layouts'][name]]
    for t in transforms:
        if t.startswith('in'):
            d = float(t[2:])
            out = [(x * (1 - d / math.hypot(x, y)), y * (1 - d / math.hypot(x, y)), yaw, l, w) for x, y, yaw, l, w in out]
        elif t.startswith('rot'):
            a = math.radians(float(t[3:]))
            c, s = math.cos(a), math.sin(a)
            out = [(c * x - s * y, s * x + c * y, yaw + a, l, w) for x, y, yaw, l, w in out]
        else:
            raise ValueError(f'unknown block transform {t!r}')
    return out


def box_corners(box):
    return corners(box[:3], box[3], box[4])


class TraderFollower(GoalFollower):
    """match2d.GoalFollower with a collision-checked back-off, like Nav2's BackUp behaviour (it simulates the
    footprint ahead and stops before contact). Without it the stand-in reverses blindly into blocks and the
    Trader gets blamed for a planner artifact. match2d's own follower stays unchanged (Event 3 results)."""
    backup_margin = .05
    # Planning clearance stays match2d's 0.35 m. Nav2's 0.45 m inflation (mppi_tuned.json) was tried: this
    # planner (Dubins words + at most two via points) then finds no clear path more often and falls back to a
    # colliding one (stress layout 53/60 -> worse). Contacts on routed legs are reported apart (routed_contacts).

    def __init__(self, car, obstacles):
        super().__init__(car)
        self.boxes = [box_corners(b) for b in obstacles]

    def command(self, pose, v, speed_limit, obstacles):
        if self.reverse_left > 0:
            x, y, yaw = pose
            behind = (x - .1 * math.cos(yaw), y - .1 * math.sin(yaw), yaw)
            fp = corners(behind, self.car.length, self.car.width)
            if any(exterior_gap(fp, b) <= self.backup_margin for b in self.boxes):
                self.reverse_left, self.path = 0., []
        return super().command(pose, v, speed_limit, obstacles)


@dataclass
class TraderConfig:
    seed: int = 0
    blocks: str = 'proposal'              # event4_blocks.json layout, 'none', or 'loop' (random stress layout)
    extra_blocks: list = field(default_factory=list)   # more (cx, cy, yaw, length, width) boxes, e.g. in tests
    start: tuple | None = None            # (x, y, yaw); None = origin +-0.25 m, random yaw (event_benchmark's spread)
    start_jitter_m: float = .25
    max_time_s: float = 450.              # maximum_wall_s of the CoppeliaSim Trader scenarios
    dt: float = .04                       # 25 Hz commands and feedback
    goal_period_s: float = 1.             # event_node sends a changed Nav2 goal at most once a second
    trader_kwargs: dict = field(default_factory=dict)
    tell_trader_blocks: bool = True       # pass the announced blocks to the Trader if it takes `obstacles`
    told_blocks: str | None = None        # layout the Trader is TOLD (None = the physical `blocks`): a wrong-layout run
    traffic: bool = False                 # two scripted dumb traders (simulation/coppeliasim/runtime/trader_traffic.py)


class TraderRun:
    def __init__(self, cfg: TraderConfig | None = None, core_factory=None):
        self.cfg = cfg = cfg or TraderConfig()
        rng = random.Random(f'trader2d/{cfg.seed}')
        if cfg.start is None:
            j = cfg.start_jitter_m
            start = (rng.uniform(-j, j), rng.uniform(-j, j), rng.uniform(-math.pi, math.pi))
        else:
            start = tuple(cfg.start)
        self.blocks = event4_blocks(cfg.blocks, cfg.seed) +[tuple(b) for b in cfg.extra_blocks]
        self.post_boxes = {p['id']: post_boxes(p) for p in POSTS}
        self.obstacles = [b for boxes in self.post_boxes.values() for b in boxes] + self.blocks
        car_cfg = CarConfig(length=SIZE[0], width=SIZE[1], max_speed=GRASS_MAX_MPS, accel=2., min_turn_radius=.55,
                            reverse_speed=.4)
        self.car = Car('trader', car_cfg, pose=start)
        self.nav = TraderFollower(car_cfg, self.obstacles)
        if core_factory is not None:
            self.core = core_factory(self)
        else:
            kw = dict(cfg.trader_kwargs)
            told = self.blocks if cfg.told_blocks is None else event4_blocks(cfg.told_blocks, cfg.seed)
            if cfg.tell_trader_blocks and told and 'obstacles' in TradingPost.__init__.__code__.co_varnames:
                kw.setdefault('obstacles', list(told))
            self.core = TradingPost((0, 0), POSTS, GEOMETRY['wheelbase_m'], GEOMETRY['track_width_m'],
                                    departure_policy=POLICY, **kw)
            self.core.estimate, self.core.order = plan_posts(start, list(self.core.posts.values()), self.core.speed)
            if hasattr(self.core, 'replan_from'):
                self.core.replan_from(start)
        self.traders = []
        if cfg.traffic:
            from trader_traffic import add_traffic
            self.traders = add_traffic(dict(name=f'trader2d_{cfg.seed}', start_pose=list(start)), cfg.seed, blocks=None)['traders']
        self.occluders = [box_corners(b) for b in self.blocks] + [r for p in POSTS for r in post_rectangles(p)]
        self.others = []                  # this step's scripted traders as boxes (cx, cy, yaw, length, width, track)
        self.contact_kind = {}
        self.struck_steps = 0             # contacts while we stood still and a scripted trader drove into us
        self.min_other_gap = math.inf
        self.t = 0.
        self.start = start
        self.goal = None
        self.goal_time = -math.inf
        self.state = None
        self.log = []
        self.result = None
        self.trades = []                  # (post, time) of referee-valid trades
        self.invalid_beeps = []
        self.beep = None                  # [post, start time, inside throughout]
        self.contact_steps = 0            # contacts while the Trader drives the car itself (DOCK, UNDOCK, DEPART_*)
        self.routed_contact_steps = 0     # contacts on Nav2 legs: the stand-in planner's, judged in CoppeliaSim
        self.contacts = {}                # obstacle label -> (first time, Trader state, 'own' | 'routed')
        self.min_block_gap = math.inf
        self.legs = []                    # per leg: reverse metres, max distance from staging while reversing fast
        self.leg = self._new_leg('start')
        self.undock = {}                  # post -> max reverse travel out of the pocket
        self.restarts = 0
        self.transitions = []

    # ------------------------------------------------------------ helpers
    def _new_leg(self, origin):
        return dict(origin=origin, target=None, reverse_m=0., fast_reverse_far_m=0., time=self.t if hasattr(self, 't') else 0.)

    def note(self, text):
        self.log.append(f'{self.t:7.2f}  {text}')

    def front_range(self, pose):
        x, y, yaw = pose
        ox, oy = x + MOUNT['x_m'] * math.cos(yaw), y + MOUNT['x_m'] * math.sin(yaw)
        best = math.inf
        for da in (-.03, 0., .03):
            u = (math.cos(yaw + da), math.sin(yaw + da))
            for box in self.obstacles + [o[:5] for o in self.others]:
                d = ray_t((ox, oy), u, box)
                if d is not None and d < best:
                    best = d
        return best if best <= 12. else None

    def sense(self, pose):
        """What the Trader gets: (its map pose, tags). Here: perfect pose + the oracle tags. realcar.py overrides it
        (odometry drift, LiDAR post fit)."""
        return pose, oracle_tags(pose, self.t, POSTS, nose_offset=SIZE[0] / 2, lidar_x=MOUNT['x_m'],
                                 hfov_rad=math.radians(CAMERA['horizontal_fov_deg_estimate']), max_range_m=TAG_RANGE_M,
                                 front_range=self.front_range(pose))

    def blocked_for(self):
        """Observation.blocked_for (s). 0 here, as game_core sent before 2026-12-09; realcar.py can wire it."""
        return 0.

    def actuate(self, target_v, k):
        """Apply one command to the car (realcar.py: minimum throttle, steering lag)."""
        self.car.step(target_v, k, self.cfg.dt)

    def next_staging(self):
        order = getattr(self.core, 'order', [])
        return tuple(self.core.posts[order[0]]['staging']) if order else None

    # ------------------------------------------------------------ one step
    def step(self):
        cfg, car = self.cfg, self.car
        pose = car.pose
        self.others = []
        for c in self.traders:
            t = keyframe_track(self.t, c)
            if t:
                self.others.append((t.x, t.y, t.yaw, t.length, t.width, t))
        belief, tags = self.sense(pose)
        tracks = []
        for o in self.others:
            # as sim_game_inputs: within LiDAR range with a clear line past blocks and post walls
            if oracle_detectable(pose, o[:2], 12., self.occluders):
                tracks.append(o[5])
        occupied = {p['id'] for p in POSTS if any(math.hypot(t.x - p['opening'][0], t.y - p['opening'][1]) < .45 for t in tracks)}
        obs = Observation(now=self.t, pose=belief, tracks=tracks, occupied_posts=occupied, tags=tags,
                          linear_speed_mps=car.v, angular_speed_rps=car.w, blocked_for=self.blocked_for())
        before = set(self.core.visited)
        d = self.core.tick(obs)
        label = d.state + (f'/{d.result}' if d.result and d.state == 'GO_TO_POST' else '')
        if label != self.state:
            self.note(f'{label:28s} goal={tuple(round(v, 2) for v in d.goal) if d.goal else None}  '
                      f'pose=({pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.2f})')
            self.transitions.append((self.t, d.state, d.result))
            if d.state == 'REALIGN':
                self.restarts += 1
            self.state = label
        # referee: a trade needs two wheels inside for the whole beep
        pid = self.core.order[0] if getattr(self.core, 'order', None) else None
        if d.beep_s and d.state == 'BEEP':
            # near beep (TRADER_NEAR_BEEP_M, 12-11): the post already left the order; its id is in the result
            if (d.result or '').startswith('near beep '):
                pid = d.result.split()[-1]
            self.beep = [pid, self.t, True]
        if self.beep is not None:
            self.beep[2] = self.beep[2] and self.core.wheels_inside(pose, self.core.posts[self.beep[0]])
            if self.t - self.beep[1] >= .5 - 1e-9:
                (self.trades if self.beep[2] else self.invalid_beeps).append((self.beep[0], round(self.beep[1], 2)))
                self.beep = None
        for post in set(self.core.visited) - before:
            self.leg['target'] = post
            self.legs.append(self.leg)
            self.leg = self._new_leg(post)
            self.undock[post] = 0.
            self.undock_from = pose
        if d.state == 'DONE':
            self.result = d.result
            return False
        # departure audit: how far the car backs out of the pocket
        if d.state in ('UNDOCK', 'UNDOCK_STOP') and self.undock:
            post = list(self.undock)[-1]
            nx, ny = self.core.posts[post]['outward']
            x0, y0, _ = self.undock_from
            self.undock[post] = max(self.undock[post], (pose[0] - x0) * nx + (pose[1] - y0) * ny)
        # drive: Nav2 stand-in for goals, direct commands otherwise (event_node.tick)
        if d.goal:
            key = tuple(round(v, 2) for v in d.goal)
            if self.goal is None or (key != self.goal and self.t - self.goal_time >= cfg.goal_period_s):
                self.goal, self.goal_time = key, self.t
                self.nav.set_goal(d.goal)
            target_v, k = self.nav.command(belief, car.v, d.speed_limit or 1., self.obstacles + [o[:5] for o in self.others])
        else:
            if self.goal is not None:
                self.goal = None
                self.nav.set_goal(None)
            vx, wz = d.velocity or (0., 0.)
            k = wz / vx if abs(vx) > 1e-6 else 0.
            target_v = vx
        k = max(-1 / MIN_RADIUS, min(1 / MIN_RADIUS, k))
        self.actuate(target_v, k)
        self.t += cfg.dt
        # route reverse between departures (the 1.60 m / 1.10 m gates count Nav2 reversing, not UNDOCK)
        if d.goal and car.v < 0:
            self.leg['reverse_m'] += -car.v * cfg.dt
            staging = self.next_staging()
            if car.v < -.03 and staging is not None:
                self.leg['fast_reverse_far_m'] = max(self.leg['fast_reverse_far_m'], distance(car.pose, staging))
        # contacts
        fp = car.footprint()
        for name, boxes in [*self.post_boxes.items(), *(('block_%d' % i, [b]) for i, b in enumerate(self.blocks))]:
            gaps = [exterior_gap(fp, box_corners(b)) for b in boxes]
            if name.startswith('block'):
                self.min_block_gap = min(self.min_block_gap, min(gaps))
            if min(gaps) <= 0:
                kind = 'routed' if d.goal else 'own'
                if d.goal:
                    self.routed_contact_steps += 1
                else:
                    self.contact_steps += 1
                if (name, kind) not in self.contacts:
                    self.contacts[(name, kind)] = (round(self.t, 2), self.state)
                    self.note(f'CONTACT ({kind}) with {name} in {self.state}')
        for o in self.others:
            gap = exterior_gap(fp, box_corners(o[:5]))
            self.min_other_gap = min(self.min_other_gap, gap)
            if gap <= 0:
                # blame: whoever closes the gap faster (ours along our heading, theirs along its velocity)
                ux, uy = o[0] - car.pose[0], o[1] - car.pose[1]
                n = math.hypot(ux, uy) or 1.
                ours = car.v * (math.cos(car.pose[2]) * ux + math.sin(car.pose[2]) * uy) / n
                theirs = -(o[5].vx * ux + o[5].vy * uy) / n
                if theirs > max(ours, 0.):
                    kind = 'struck'
                elif ours > .01:
                    kind = 'routed' if d.goal else 'own'
                else:                     # neither closing (no contact physics here): the episode keeps its cause
                    kind = self.contact_kind.get(o[5].id, 'struck')
                self.contact_kind[o[5].id] = kind
                if kind == 'struck':
                    self.struck_steps += 1
                elif kind == 'routed':
                    self.routed_contact_steps += 1
                else:
                    self.contact_steps += 1
                if (o[5].id, kind) not in self.contacts:
                    self.contacts[(o[5].id, kind)] = (round(self.t, 2), self.state)
                    self.note(f'CONTACT ({kind}) with {o[5].id} in {self.state}')
        if self.state != 'EXIT' and any(max(abs(x), abs(y)) > BOUND for x, y in fp):
            self.result = 'out_of_bounds'
            return False
        return True

    def run(self):
        while self.t < self.cfg.max_time_s:
            if not self.step():
                break
        else:
            self.result = 'timeout'
        self.leg['target'] = 'exit'
        self.legs.append(self.leg)
        return self.finish(self.summary())

    def summary(self):
        exited = bool(self.result and self.result.startswith('exited'))
        return dict(seed=self.cfg.seed, blocks=self.cfg.blocks, start=tuple(round(v, 3) for v in self.start),
                    result=self.result, exited=exited, time_s=round(self.t, 2),
                    order=[p for p, _ in self.trades], trades=len(self.trades), invalid_beeps=self.invalid_beeps,
                    contact_steps=self.contact_steps, routed_contact_steps=self.routed_contact_steps,
                    contacts={f'{n} ({k})': v for (n, k), v in self.contacts.items()}, restarts=self.restarts,
                    min_block_gap_m=round(self.min_block_gap, 3) if self.blocks else None,
                    struck_steps=self.struck_steps,
                    min_other_gap_m=round(self.min_other_gap, 3) if self.traders else None,
                    undock_m={k: round(v, 3) for k, v in self.undock.items()},
                    route_reverse_m={f"{l['origin']}->{l['target']}": round(l['reverse_m'], 3) for l in self.legs},
                    fast_reverse_far_m={f"{l['origin']}->{l['target']}": round(l['fast_reverse_far_m'], 3) for l in self.legs},
                    passed=exited and len(self.trades) == 4 and self.contact_steps == 0 and self.restarts == 0
                    and all(l['reverse_m'] <= POLICY['route_reverse_limit_m'] for l in self.legs)
                    and all(l['fast_reverse_far_m'] <= POLICY['staging_reverse_zone_m'] for l in self.legs)
                    and all(v <= POLICY['reverse_limit_m'] for v in self.undock.values()),
                    # passed = every gate the Trader owns; clean = passed and no contact on Nav2-routed legs either
                    clean=None)

    def finish(self, s):
        s['clean'] = s['passed'] and self.routed_contact_steps == 0
        return s


def run_one(seed, **kw):
    return TraderRun(TraderConfig(seed=seed, **kw)).run()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--seeds', type=int, default=0, help='run seeds 0..N-1 (or from --seed) and summarise')
    ap.add_argument('--blocks', default='proposal', help="event4_blocks.json layout or 'none'")
    ap.add_argument('--start', help='x,y,yaw (default: origin +-0.25 m, random yaw)')
    ap.add_argument('--blind', action='store_true', help='do not tell the Trader where the blocks are')
    ap.add_argument('--traffic', action='store_true', help='two scripted dumb traders (trader_traffic.py)')
    ap.add_argument('--set', action='append', default=[], help='TradingPost keyword, e.g. --set prestage_distance_m=None')
    ap.add_argument('--workers', type=int, default=8, help='parallel processes for --seeds')
    ap.add_argument('-v', '--verbose', action='store_true')
    a = ap.parse_args(argv)
    kw = dict(blocks=a.blocks, tell_trader_blocks=not a.blind, traffic=a.traffic,
              trader_kwargs={k: (None if v == 'None' else float(v)) for k, v in (s.split('=', 1) for s in a.set)})
    if a.start:
        kw['start'] = tuple(float(v) for v in a.start.split(','))
    if not a.seeds:
        run = TraderRun(TraderConfig(seed=a.seed, **kw))
        s = run.run()
        if a.verbose:
            print('\n'.join(run.log))
        print(json.dumps(s, indent=1))
        return s
    seeds = range(a.seed, a.seed + a.seeds)
    if a.workers > 1:
        import functools
        import multiprocessing
        with multiprocessing.Pool(a.workers) as pool:
            rows = pool.map(functools.partial(run_one, **kw), seeds)
    else:
        rows = [run_one(seed, **kw) for seed in seeds]
    for s in rows:
        worst = max(s['route_reverse_m'].values())
        print(f"seed {s['seed']:3d}  {'PASS' if s['passed'] else 'FAIL'}  {s['result'][:40]:40s} {s['time_s']:7.2f} s  "
              f"trades {s['trades']}  own contacts {s['contact_steps']:4d}  routed {s['routed_contact_steps']:4d} "
              f"{sorted(s['contacts'])}  struck {s['struck_steps']}  restarts {s['restarts']}  "
              f"block gap {s['min_block_gap_m']}  worst route reverse {worst:.2f}")
    ok = [s for s in rows if s['passed']]
    times = sorted(s['time_s'] for s in ok)
    print(f"\n{len(ok)}/{len(rows)} pass; median pass time {times[len(times) // 2] if times else float('nan'):.1f} s; "
          f"clean (no routed contact either) {sum(s['clean'] for s in rows)}/{len(rows)}; "
          f"runs with an own (Trader-driven) contact {sum(s['contact_steps'] > 0 for s in rows)}; "
          f"with a routed (Nav2 stand-in) contact {sum(s['routed_contact_steps'] > 0 for s in rows)}")
    return rows


if __name__ == '__main__':
    main()
