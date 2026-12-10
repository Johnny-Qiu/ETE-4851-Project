"""Event 3 head-to-head 2D match: the real Hunter and Evader state machines against each other.

ROS-free and fast (a 3-minute match runs in well under a second), so strategies can be tuned over many seeds
before going to CoppeliaSim or the car. What is real and what is a stand-in:

- REAL: robot_navigation.hunter.Hunter and robot_navigation.evader.Evader (same classes event_node.py runs),
  constructed with the same arguments event_node.py uses.
- STAND-IN for Nav2 + MPPI: GoalFollower, a pure-pursuit follower on a short heading-aware path, limited by a
  minimum turning radius, max speed and acceleration, with a simple detour around obstacles. It can reverse a
  short distance to a goal behind it.
- Perception (sensing='scan', default): simulated RPLIDAR C1 scans (0.72 deg steps, 10 Hz, range noise, sensor
  0.14 m ahead of centre, front 180 deg only on our car) through the REAL robot_perception cluster() rules (>= 3
  points per blob) and Kalman Tracker. Blobs are labelled by the object most of their points hit (car / block /
  post), standing in for the camera classifier. sensing='points' is the old optimistic model (seen if the centre or
  any one footprint corner has a clear line, true position + noise, finite-difference velocity).
- Opponent model (evader_model): 'ours' = our Evader on our 4WS car; 'diff' = the same Evader logic on a
  differential-drive robot (turns in place, never backs out of its hide, 360 deg LiDAR); 'diff_post' = that robot
  hiding at the corner posts (escape-length limit lifted); opponents.LEAGUE names = scripted opponents that are
  not our Evader (opponents.py), each with its parameters drawn per seed.
- STAND-IN for the referee: valid shot = beep while closest exterior gap < 18 in (0.457 m) and clear line of sight;
  extraction = any footprint corner inside the diagonally opposite zone; out of bounds; 3:00 timeout.

Run:  python simulation/match2d/match2d.py --seed 3            (one match, prints the event log)
      python simulation/match2d/batch.py --seeds 50            (win rates)
      python simulation/match2d/render.py --seed 3 --out x.mp4 (video)
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'robot_navigation'))
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'robot_perception'))
from robot_perception import tracking  # noqa: E402
from robot_navigation.event_common import BOUND, Decision, Observation, Track, corners, exterior_gap, wrap  # noqa: E402
from robot_navigation.evader import Evader  # noqa: E402
from robot_navigation.goal_follower import curve_speed_cap  # noqa: E402
from robot_navigation.hunter import Hunter  # noqa: E402
import opponents  # noqa: E402
from overblock import IN, AmbushHunter, OverBlockCamera  # noqa: E402

SHOT_RANGE = 0.457  # 18 in, rule limit
POST_XY = 7.763542982482911  # config/event_posts.json
POST_SIZE = (0.812, 0.406)   # width across the opening x depth along the outward axis (config/event_posts.json)
POCKET = (0.4064, 0.2032)    # pocket width x depth; the opening faces outward, away from the origin
HUNTER_SEARCH = [(0., 0.), (-5., 5.), (0., 0.), (5., 5.), (0., 0.), (-5., -5.), (0., 0.), (5., -5.)]  # event_node.py


def hunter_search_points(style, rng):
    """Sim-only Hunter search patterns (same Hunter class, different tours) so the Evader is not tuned to one."""
    if style == 'spiral':    # hunter.py default (outward spiral from ahead of the Hunter), no fixed tour
        return None
    if style == 'tour':      # old event_node.py tour (hunter.py now spirals, style 'spiral')
        return HUNTER_SEARCH
    if style == 'guard':     # circles the centre, where every escape converges
        return [(1.4, 1.4), (-1.4, 1.4), (-1.4, -1.4), (1.4, -1.4)]
    if style == 'square':    # corners of the inner square
        return [(4., 4.), (-4., 4.), (-4., -4.), (4., -4.)]
    if style == 'shuffle':   # random viewpoints 2-7 m out, back through the centre
        pts = []
        for _ in range(6):
            r, a = rng.uniform(2, 7), rng.uniform(0, 2 * math.pi)
            pts += [(r * math.cos(a), r * math.sin(a)), (0., 0.)]
        return pts
    if style == 'posts':     # v7 (sim-only, not in the v6 mix): also checks the U posts from their open side
        out = []             # (the organisers expect Evaders "inside a U"); random post order, back via the centre
        for sx, sy in rng.sample([(1, 1), (-1, 1), (-1, -1), (1, -1)], 4):
            out += [(sx * 4., sy * 4.), (sx * (POST_XY + 2.), sy * (POST_XY + 2.)), (0., 0.)]
        return out
    raise ValueError(style)


HUNTER_STYLES = ('tour', 'guard', 'square', 'shuffle')


class MemoryHunter:
    """Sim-only wrapper (hunter.py unchanged): when the real Hunter loses the Evader and would go back to its search
    tour, drive to where the Evader was last seen, pushed ahead along its last velocity, before searching again.
    Tests the Evader against an opponent that does not forget, so hiding tricks are not tuned to a forgetful one."""

    def __init__(self, inner, memory_s=8., lead_s=1.5, speed=1.5):
        self.inner, self.memory_s, self.lead_s, self.speed = inner, memory_s, lead_s, speed
        self.last = None   # (t, x, y, vx, vy)

    def tick(self, o):
        seen = [t for t in o.tracks if 0 <= o.now - t.seen < .3 and not t.known_post and not t.grey_block]
        if seen:
            t = min(seen, key=lambda t: math.hypot(t.x - o.pose[0], t.y - o.pose[1]))
            self.last = (o.now, t.x, t.y, t.vx, t.vy)
        d = self.inner.tick(o)
        if d.state != 'SEARCH' or self.last is None or o.now - self.last[0] > self.memory_s:
            return d
        t0, x, y, vx, vy = self.last
        lead = min(self.lead_s, o.now - t0)
        q = (max(-BOUND + .8, min(BOUND - .8, x + vx * lead)), max(-BOUND + .8, min(BOUND - .8, y + vy * lead)))
        if math.hypot(q[0] - o.pose[0], q[1] - o.pose[1]) < .6:
            self.last = None   # nothing there: back to the search tour
            return d
        return Decision('SEARCH_LAST_SEEN', goal=(*q, math.atan2(q[1] - o.pose[1], q[0] - o.pose[0])), speed_limit=self.speed)


# ---------------------------------------------------------------- configuration
@dataclass
class CarConfig:
    length: float = 0.40
    width: float = 0.30
    max_speed: float = 1.2          # m/s, cap on top of Decision.speed_limit
    accel: float = 1.0              # m/s^2 (also braking)
    min_turn_radius: float = 0.55   # m, 4WS opposite-phase
    reverse_speed: float = 0.4
    # drive 'ackermann' (our 4WS car: curvature-limited) or 'diff' (differential drive: turns in place; yaw rate
    # and yaw acceleration limits; wheel speeds |v| +- w*track/2 within max_speed, so turning costs forward
    # speed; lateral grip |v*w| <= lat_accel).
    drive: str = 'ackermann'
    max_yaw_rate: float = 3.0       # rad/s (diff)
    yaw_accel: float = 10.          # rad/s^2 (diff)
    track: float = 0.25             # m, wheel separation (diff)
    lat_accel: float = 4.           # m/s^2, ~0.4 g on grass (diff)
    lidar_fov_deg: float = 180.     # our C1: rear half blocked by the car body (SHARED_NOTES "Sensors")
    lidar_offset: float = 0.1397    # m ahead of centre
    grip_accel: float | None = None  # m/s^2, our 4WS car only: speed capped at sqrt(grip_accel / curvature) in turns
                                     # (None = no cap; measure with johnny/diagnostics/circle_slip.py, lateral_g * 9.81)


def diff_car():
    """An opponent differential-drive robot (assumed: our size and top speed, 360 deg LiDAR at its centre)."""
    return CarConfig(drive='diff', min_turn_radius=0.05, lidar_fov_deg=360., lidar_offset=0.)


@dataclass
class Sensor:
    """One detector on a car: range, horizontal field of view centred on the heading, and how long the target
    must stay in view before the software reports it (simpler trackers need several scans)."""
    range: float = 10.
    fov_deg: float = 360.
    confirm_s: float = 0.
    # Scan sensing only: True = mounted above the 8 in cover (a car behind a block or post still returns), False =
    # below it, None = follow MatchConfig.hunter_tall (every profile before 2026-12-09). Mixed values give the Hunter
    # one tracker per sensor (MultiScanTracker) instead of one merged LiDAR.
    see_over: object = None


# Opponents for the v6 scorecard (Johnny 2026-12-05: all four other teams use differential drive; three are a bit
# slower than us with a LiDAR like ours and a slightly smaller robot; one is faster, with a front 180 deg LiDAR and
# a stereo camera). Exact numbers are guesses until measured: see EVADER_TUNING_LOG.md v6.
# 2026-12-08 (Johnny 2026-12-06: assume every team has a 12 m LiDAR like our RPLIDAR C1): typical 6 -> 12 m, strong
# front LiDAR 10 -> 12 m (its 8 m stereo camera kept); our own LiDAR MatchConfig.lidar_range 10 -> 12 m.
OPPONENTS = {
    'twin': dict(),   # pre-v6 sim: a copy of our car and our 360 deg LiDAR (MatchConfig.lidar_range)
    # v6-v8 numbers used max_yaw_rate 2.5 rad/s and a lat_accel 1.5 yaw cap (pre-merge diff model); kept here.
    'typical': dict(hunter=dict(drive='diff', length=.30, width=.30, max_speed=1.0, min_turn_radius=.15,
                                max_yaw_rate=2.5, lat_accel=1.5, lidar_fov_deg=360., lidar_offset=0.),
                    hunter_sensors=(Sensor(12., 360., .5),), hunter_memory=False),
    'strong': dict(hunter=dict(drive='diff', length=.30, width=.30, max_speed=1.35, min_turn_radius=.15,
                               max_yaw_rate=2.5, lat_accel=1.5, lidar_fov_deg=180., lidar_offset=0.),
                   hunter_sensors=(Sensor(12., 180.), Sensor(8., 90.)), hunter_memory=True),
    # 2026-12-09 (Johnny): Friday's strong team = low front 180 deg LiDAR (blocked by the 8 in blocks) + a high
    # forward stereo camera trained on robots (sees over the blocks). Both face forward: its rear is blind.
    'strong_hybrid': dict(hunter=dict(drive='diff', length=.30, width=.30, max_speed=1.35, min_turn_radius=.15,
                                      max_yaw_rate=2.5, lat_accel=1.5, lidar_fov_deg=180., lidar_offset=0.),
                          hunter_sensors=(Sensor(12., 180., see_over=False), Sensor(8., 90., see_over=True)),
                          hunter_memory=True),
}


def opponent_config(name, **kw):
    """MatchConfig for one opponent profile; kw are extra MatchConfig fields (seed, n_blocks, ...)."""
    prof = dict(OPPONENTS[name])
    if 'hunter' in prof:
        prof['hunter'] = CarConfig(**prof['hunter'])
    prof.update(kw)
    return MatchConfig(**prof)


@dataclass
class MatchConfig:
    seed: int = 0
    dt: float = 0.05                # s, physics + strategy tick (20 Hz)
    duration: float = 180.
    hunter_spawn_s: float = 60.
    lidar_range: float = 12.        # m, RPLIDAR C1 (was 10 before 2026-12-08)
    sensing: str = 'scan'           # 'scan' (realistic LiDAR + real tracker) or 'points' (old optimistic model)
    lidar_step_deg: float = 0.72    # RPLIDAR C1 at 10 Hz
    lidar_hz: float = 10.
    range_noise: float = 0.02       # m, 1-sigma per return (scan)
    track_noise: float = 0.03       # m, 1-sigma position noise (points)
    evader_model: str = 'ours'      # 'ours', 'diff', 'diff_post', or an opponents.LEAGUE name (see module doc)
    n_blocks: int = 3               # cinder blocks (cover), random in the inner field
    # 'random' (n_blocks anywhere 2.5-6.5 m out) or the announced layout of the proposed rules (event_blocks.json):
    # 'pinwheel' (coin flip per seed), 'ccw' or 'cw'. With an announced layout n_blocks is ignored, every Evader
    # knows the blocks (the Hunter still finds them as grey_block tracks, as on the real car).
    block_layout: str = 'random'
    # Blocks reach the Hunter as grey_block tracks. Off by default: the current Hunter treats a block as an
    # intercept target and parks beside it (see SHARED_NOTES 2026-12-04). Turn on to test a Hunter fix.
    hunter_sees_blocks: bool = False
    hunter: CarConfig = field(default_factory=CarConfig)
    hunter_style: str = 'tour'      # see hunter_search_points
    hunter_spawn_yaw: object = 0.   # heading when placed at the origin (rad); None = uniform random from the seed
    hunter_memory: bool = False     # wrap the Hunter in MemoryHunter (chases the last-seen Evader position)
    hunter_sensors: tuple = ()      # Sensor(...) list for the Hunter; empty = a LiDAR of lidar_range, cfg.hunter.lidar_fov_deg
    rule_checks: bool = True        # Evader rule violations end the match as a Hunter win
    evader_scans: bool = True       # Evader gets only the posts up front and finds blocks with its own LiDAR
    evader_kwargs: dict = field(default_factory=dict)  # extra Evader(...) tunables, e.g. {'threat_radius': 6}
    evader: CarConfig = field(default_factory=CarConfig)
    # Over-the-block camera upper bound (overblock.py): None = off, the opponent's top height in m, or 'oracle'.
    overblock_cam: object = None
    # Opponent height (2026-12-07): True = the Hunter's sensor sees over 8 in cover (cinder blocks AND the U posts,
    # both 8 in), so nothing on the field hides us from it. Our cameras (lens 8.07 in) also see it over cover.
    hunter_tall: bool = False
    # The Evader's sensor sees over the 8 in cover (a tall opponent Evader; set by the friday30 twin).
    evader_tall: bool = False
    # Our Evader's front + rear cameras fused with its LiDAR (camsim.py, robot_perception/fusion.py).
    evader_cameras: bool = False
    # Our Hunter's front + rear cameras through robot_perception.camera_gate (2026-12-09, Johnny "is the camera worth
    # it for our Hunter?"): None = off; else a dict of camsim.CameraSim kwargs (rate_hz, near_m, max_m, p_near,
    # latency_s, target_tall = the opponent Evader shows above the 8 in cover) plus 'gate' = CameraGate kwargs.
    hunter_cameras: object = None
    overblock_parallax_m: float = 0.3
    overblock_ambush: bool = False  # wrap the Hunter in overblock.AmbushHunter (waits in the block's shadow)
    overblock_behind_m: float = 0.55   # AmbushHunter: wait this far past the block's face (larger = on the escape line)
    # Our Evader's rear camera as a chaser detector (RearCamConfig; None = off, the Evader is blind behind its front
    # 180 deg LiDAR as the real car is today). Only for evader_model 'ours' with sensing 'scan'.
    rear_cam: object = None
    # Our Evader's speed limit for decisions that set none (DEPLOY, ...): event_node publishes `speed_limit or 1.0`, so
    # with the simple follower only FLEE (speed_limit 1.5) reaches evader.max_speed. None = the car's max_speed (old).
    evader_default_speed_limit: float | None = None


# ---------------------------------------------------------------- geometry helpers
def seg_hits_box(a, b, box, inflate=0.):
    """Segment a-b against an oriented box (cx, cy, yaw, length, width), Liang-Barsky in box frame."""
    cx, cy, yaw, L, W = box
    c, s = math.cos(-yaw), math.sin(-yaw)
    def local(p):
        dx, dy = p[0] - cx, p[1] - cy
        return dx * c - dy * s, dx * s + dy * c
    (x0, y0), (x1, y1) = local(a), local(b)
    hx, hy = L / 2 + inflate, W / 2 + inflate
    t0, t1 = 0., 1.
    for p, q in ((-(x1 - x0), x0 + hx), (x1 - x0, hx - x0), (-(y1 - y0), y0 + hy), (y1 - y0, hy - y0)):
        if p == 0:
            if q < 0:
                return False
            continue
        r = q / p
        if p < 0:
            t0 = max(t0, r)
        else:
            t1 = min(t1, r)
        if t0 > t1:
            return False
    return True


def point_in_box(p, box, inflate=0.):
    cx, cy, yaw, L, W = box
    dx, dy = p[0] - cx, p[1] - cy
    c, s = math.cos(-yaw), math.sin(-yaw)
    return abs(dx * c - dy * s) <= L / 2 + inflate and abs(dx * s + dy * c) <= W / 2 + inflate


def post_solid(cx, cy):
    """A post as one solid box (x, y, yaw, length, width): length along the outward axis = the 16 in depth, so
    the 32 in back wall faces the origin. (Before 2026-12-05 the box was turned 90 deg: narrow side to the origin.)"""
    return (cx, cy, math.atan2(cy, cx), POST_SIZE[1], POST_SIZE[0])


def post_parts(cx, cy):
    """The U as three boxes (back wall + two arms) so a car can park in the 16 x 8 in pocket."""
    yaw = math.atan2(cy, cx)
    ux, uy = math.cos(yaw), math.sin(yaw)
    tx, ty = -uy, ux
    D, W = POST_SIZE[1], POST_SIZE[0]
    pw, pd = POCKET
    back = D - pd                         # back wall thickness along the axis
    arm = (W - pw) / 2                    # arm thickness across the axis
    bc = -D / 2 + back / 2                # back wall centre, along the axis from the post centre
    ac = D / 2 - pd / 2                   # arm centres, along the axis
    off = pw / 2 + arm / 2
    return [(cx + ux * bc, cy + uy * bc, yaw, back, W)] + [
        (cx + ux * ac + side * tx * off, cy + uy * ac + side * ty * off, yaw, pd, arm) for side in (1, -1)]


def post_pockets():
    """(x, y, outward yaw) of each pocket's back face midpoint: where a car reversing in stops."""
    out = []
    for sx in (1, -1):
        for sy in (1, -1):
            cx, cy = sx * POST_XY, sy * POST_XY
            yaw = math.atan2(cy, cx)
            d = POST_SIZE[1] / 2 - POCKET[1]
            out.append((cx + math.cos(yaw) * d, cy + math.sin(yaw) * d, yaw))
    return out


def ray_t(o, u, box):
    """Distance along the unit ray o + t*u to where it enters an oriented box; None if it misses (or starts inside)."""
    cx, cy, yaw, L, W = box
    c, s = math.cos(yaw), math.sin(yaw)
    ox, oy = o[0] - cx, o[1] - cy
    p = (ox * c + oy * s, -ox * s + oy * c)
    d = (u[0] * c + u[1] * s, -u[0] * s + u[1] * c)
    t0, t1 = -math.inf, math.inf
    for i, h in ((0, L / 2), (1, W / 2)):
        if abs(d[i]) < 1e-12:
            if abs(p[i]) > h:
                return None
            continue
        a, b = (-h - p[i]) / d[i], (h - p[i]) / d[i]
        t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
    return t0 if t1 >= t0 > 0 else None


def angular_span(o, box):
    """(centre bearing, half-width of the box's angular extent seen from o, nearest corner distance)."""
    ac = math.atan2(box[1] - o[1], box[0] - o[0])
    rel = [wrap(math.atan2(p[1] - o[1], p[0] - o[0]) - ac) for p in corners(box[:3], box[3], box[4])]
    near = min(math.hypot(p[0] - o[0], p[1] - o[1]) for p in corners(box[:3], box[3], box[4]))
    return ac + (max(rel) + min(rel)) / 2, (max(rel) - min(rel)) / 2, near


def make_field(rng, n_blocks):
    posts = [part for sx in (1, -1) for sy in (1, -1) for part in post_parts(sx * POST_XY, sy * POST_XY)]
    blocks = []
    while len(blocks) < n_blocks:
        r, a = rng.uniform(2.5, 6.5), rng.uniform(0, 2 * math.pi)
        x, y = r * math.cos(a), r * math.sin(a)
        if min(abs(x), abs(y)) < 1.2 or any(math.hypot(x - b[0], y - b[1]) < 3 for b in blocks):
            continue
        blocks.append((x, y, rng.uniform(0, math.pi), 0.41, 0.20))
    return posts, blocks


BLOCKS_JSON = ROOT / 'ros2_ws' / 'src' / 'robot_navigation' / 'config' / 'event_blocks.json'


def announced_blocks(layout, seed=0):
    """Fixed cinder blocks from config/event_blocks.json (proposed Event 3 rules, docs/RULES_CHANGES.md).

    layout 'ccw' / 'cw', or 'pinwheel' = the referee's coin flip, drawn from the seed. Returns (name, boxes)."""
    cfg = json.loads(BLOCKS_JSON.read_text())
    if layout == 'pinwheel':
        layout = random.Random(f'coin/{seed}').choice(('ccw', 'cw'))
    size = cfg['block_size_m']
    return layout, [(b['x'], b['y'], b['yaw_rad'], size['length'], size['width']) for b in cfg['layouts'][layout]]


# ---------------------------------------------------------------- Nav2 stand-in
def dubins_paths(start, goal, R):
    """All six Dubins words from start=(x,y,yaw) to goal=(x,y,yaw); yields (length, [(seg_type, seg_len)])."""
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    D = math.hypot(dx, dy) / R
    th = math.atan2(dy, dx)
    a, b = (start[2] - th) % (2 * math.pi), (goal[2] - th) % (2 * math.pi)
    sa, sb, ca, cb, cab = math.sin(a), math.sin(b), math.cos(a), math.cos(b), math.cos(a - b)
    m = lambda v: v % (2 * math.pi)
    out = []
    p = 2 + D * D - 2 * cab + 2 * D * (sa - sb)
    if p >= 0:
        t = math.atan2(cb - ca, D + sa - sb); q = math.sqrt(p)
        out.append(('LSL', m(-a + t), q, m(b - t)))
    p = 2 + D * D - 2 * cab + 2 * D * (sb - sa)
    if p >= 0:
        t = math.atan2(ca - cb, D - sa + sb); q = math.sqrt(p)
        out.append(('RSR', m(a - t), q, m(-b + t)))
    p = -2 + D * D + 2 * cab + 2 * D * (sa + sb)
    if p >= 0:
        q = math.sqrt(p); t = math.atan2(-ca - cb, D + sa + sb) - math.atan2(-2, q)
        out.append(('LSR', m(-a + t), q, m(-b + t)))
    p = -2 + D * D + 2 * cab - 2 * D * (sa + sb)
    if p >= 0:
        q = math.sqrt(p); t = math.atan2(ca + cb, D - sa - sb) - math.atan2(2, q)
        out.append(('RSL', m(a - t), q, m(b - t)))
    p = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8
    if abs(p) <= 1:
        q = m(2 * math.pi - math.acos(p)); t = m(a - math.atan2(ca - cb, D - sa + sb) + q / 2)
        out.append(('RLR', t, q, m(a - b - t + q)))
    p = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8
    if abs(p) <= 1:
        q = m(2 * math.pi - math.acos(p)); t = m(-a - math.atan2(ca - cb, D + sa - sb) + q / 2)
        out.append(('LRL', t, q, m(m(b) - a - t + 2 * q)))
    for word, *ls in out:
        segs = [(c, l * R) for c, l in zip(word, ls)]
        end = sample_path(start, segs, R, step=0.25)[-1]
        # Endpoint check: drops any word whose closed form does not land on the goal (LRL edge cases).
        if math.hypot(end[0] - goal[0], end[1] - goal[1]) < 0.02 and abs(wrap(end[2] - goal[2])) < 0.02:
            yield R * sum(ls), segs


def sample_path(start, segs, R, step=0.1):
    x, y, yaw = start
    pts = [(x, y, yaw)]
    for c, length in segs:
        n = max(1, int(math.ceil(length / step)))
        ds = length / n
        k = {'L': 1 / R, 'R': -1 / R, 'S': 0.}[c]
        for _ in range(n):
            if k:
                nyaw = yaw + k * ds
                x += (math.sin(nyaw) - math.sin(yaw)) / k
                y -= (math.cos(nyaw) - math.cos(yaw)) / k
                yaw = nyaw
            else:
                x += ds * math.cos(yaw); y += ds * math.sin(yaw)
            pts.append((x, y, yaw))
    return pts


class GoalFollower:
    """Nav2 + MPPI stand-in for strategy testing only (tunables are class attributes).

    Plans the shortest collision-free Dubins path (forward-only, min turning radius) to the goal pose, with one
    via point beside a blocking obstacle if every direct word collides, then tracks it with pure pursuit.
    Replans when the goal moves or we drift off the path. Stopped on the goal but outside the yaw tolerance
    -> reverse a short way and re-approach (a Nav2 recovery-like behaviour).
    """
    lookahead = 0.5
    xy_tol = 0.08
    yaw_tol = 0.10
    off_path = 0.4
    backoff = 1.0
    clearance = 0.35     # obstacle inflation for planning (half car width + margin)
    goal_move = 0.05     # replan threshold
    max_lat_accel = 2.0  # m/s^2; curve speed cap as the real goal_follower.py (J31 prep 2026-12-08), 0 = off

    def __init__(self, car: CarConfig):
        self.car = car
        self.goal = None
        self.path = []
        self.i = 0
        self.done = False
        self.reverse_left = 0.

    def set_goal(self, goal):
        if goal is None:
            self.goal, self.path = None, []
            return
        g = (goal[0], goal[1], goal[2] if len(goal) > 2 and goal[2] is not None else None)
        if self.goal is not None and math.hypot(g[0] - self.goal[0], g[1] - self.goal[1]) < self.goal_move and (
                g[2] is None or self.goal[2] is None or abs(wrap(g[2] - self.goal[2])) < 0.05):
            return
        self.goal, self.path, self.done = g, [], False

    def _collides(self, pts, obstacles):
        return any(point_in_box(p, box, self.clearance) for p in pts[::2] for box in obstacles)

    def plan(self, pose, obstacles):
        R = self.car.min_turn_radius
        gx, gy, gyaw = self.goal
        if gyaw is None:
            gyaw = math.atan2(gy - pose[1], gx - pose[0])
        goal = (gx, gy, gyaw)
        best = None
        for length, segs in sorted(dubins_paths(pose, goal, R), key=lambda z: z[0]):
            pts = sample_path(pose, segs, R)
            if not self._collides(pts[3:], obstacles):
                best = pts
                break
        if best is None:  # via points beside blocking obstacles, either side; two if one is not enough
            direct = sample_path(pose, min(dubins_paths(pose, goal, R), key=lambda z: z[0])[1], R)
            h = math.atan2(gy - pose[1], gx - pose[0])

            def vias(a, b):
                seg = sample_path(a, min(dubins_paths(a, b, R), key=lambda z: z[0])[1], R)
                out = []
                for box in obstacles:
                    if self._collides(seg, [box]):
                        off = max(box[3], box[4]) / 2 + self.clearance + 0.6
                        out += [(box[0] - s * off * math.sin(h), box[1] + s * off * math.cos(h), h) for s in (1, -1)]
                return out

            def leg(a, b):
                length, segs = min(dubins_paths(a, b, R), key=lambda z: z[0])
                return length, sample_path(a, segs, R)

            cands = []
            for via in vias(pose, goal):
                (la, pa), (lb, pb) = leg(pose, via), leg(via, goal)
                pts = pa + pb[1:]
                bad = self._collides(pts[3:], obstacles)
                cands.append((bad, la + lb, pts))
                if bad:   # a second via around whatever this route still hits
                    for via2 in vias(via, goal) + vias(pose, via):
                        first, second = (via, via2) if self._collides(pb, obstacles) else (via2, via)
                        (l1, p1), (l2, p2), (l3, p3) = leg(pose, first), leg(first, second), leg(second, goal)
                        pts2 = p1 + p2[1:] + p3[1:]
                        cands.append((self._collides(pts2[3:], obstacles), l1 + l2 + l3, pts2))
            best = min(cands, key=lambda z: (z[0], z[1]))[2] if cands else direct
        self.path, self.i = best, 0

    def command(self, pose, v, speed_limit, obstacles):
        """Return (target_speed, curvature)."""
        if self.goal is None:
            return 0., 0.
        x, y, yaw = pose
        gx, gy, gyaw = self.goal
        d = math.hypot(gx - x, gy - y)
        if self.reverse_left > 0:
            self.reverse_left -= abs(v) * 0.05
            return -self.car.reverse_speed, 0.
        if self.done:
            bad = d > 3 * self.xy_tol or (gyaw is not None and abs(wrap(gyaw - yaw)) > self.yaw_tol)
            if bad and abs(v) < 0.02:
                self.done, self.path = False, []
                self.reverse_left = self.backoff
                return -self.car.reverse_speed, 0.
            return 0., 0.
        if not self.path:
            self.plan(pose, obstacles)
        # progress along the path: nearest point in a forward window
        window = self.path[self.i:self.i + 30]
        j = min(range(len(window)), key=lambda n: math.hypot(window[n][0] - x, window[n][1] - y))
        self.i += j
        near = self.path[self.i]
        if math.hypot(near[0] - x, near[1] - y) > self.off_path:
            self.plan(pose, obstacles)
            near = self.path[0]
        remaining = (len(self.path) - 1 - self.i) * 0.1
        if remaining < 0.05 or d < self.xy_tol and self.i > len(self.path) - 5:
            self.done = True
            return 0., 0.
        n_ahead = int(self.lookahead / 0.1)
        tx, ty, _ = self.path[min(len(self.path) - 1, self.i + n_ahead)]
        if self.i + n_ahead >= len(self.path) - 1:  # extend the carrot past the goal on its heading
            ext = self.lookahead - remaining
            tx, ty = tx + ext * math.cos(self.path[-1][2]), ty + ext * math.sin(self.path[-1][2])
        err = wrap(math.atan2(ty - y, tx - x) - yaw)
        kmax = 1 / self.car.min_turn_radius
        k = max(-kmax, min(kmax, 2 * math.sin(err) / self.lookahead))
        vmax = min(self.car.max_speed, speed_limit or self.car.max_speed)
        decel = self.car.accel * 0.8
        stop_speed = math.sqrt(2 * decel * max(0., remaining))
        curve = curve_speed_cap(self.path, self.i, k, self.max_lat_accel, decel, vmax * vmax / (2 * decel))
        return min(vmax, stop_speed, curve, max(0.3, vmax * math.cos(min(abs(err), 1.2)))), k


class DiffFollower(GoalFollower):
    """Nav2 stand-in for a differential-drive robot: the same path planner (near-zero turning radius, so straight
    legs with turns in place), tracked by turning toward a carrot and driving when roughly facing it. Returns
    (v, w), not (v, curvature)."""
    turn_first = 0.9     # rad: heading error above which it turns in place before driving
    k_yaw = 3.0

    def command(self, pose, v, speed_limit, obstacles):
        if self.goal is None:
            return 0., 0.
        x, y, yaw = pose
        gx, gy, gyaw = self.goal
        if self.reverse_left > 0:
            self.reverse_left -= abs(v) * 0.05
            return -self.car.reverse_speed, 0.
        wmax = self.car.max_yaw_rate
        if self.done:
            if math.hypot(gx - x, gy - y) > 3 * self.xy_tol:
                self.done, self.path = False, []
            elif gyaw is not None and abs(wrap(gyaw - yaw)) > self.yaw_tol / 2:
                return 0., max(-wmax, min(wmax, self.k_yaw * wrap(gyaw - yaw)))
            else:
                return 0., 0.
        if not self.path:
            self.plan(pose, obstacles)
        window = self.path[self.i:self.i + 30]
        j = min(range(len(window)), key=lambda n: math.hypot(window[n][0] - x, window[n][1] - y))
        self.i += j
        near = self.path[self.i]
        if math.hypot(near[0] - x, near[1] - y) > self.off_path:
            self.plan(pose, obstacles)
        remaining = (len(self.path) - 1 - self.i) * 0.1
        if remaining < 0.05 or math.hypot(gx - x, gy - y) < self.xy_tol:
            self.done = True
            return 0., 0.
        tx, ty, _ = self.path[min(len(self.path) - 1, self.i + int(self.lookahead / 0.1))]
        if math.hypot(tx - x, ty - y) < 1e-6:
            tx, ty = gx, gy
        err = wrap(math.atan2(ty - y, tx - x) - yaw)
        w = max(-wmax, min(wmax, self.k_yaw * err))
        vmax = min(self.car.max_speed, speed_limit or self.car.max_speed)
        stop_speed = math.sqrt(2 * self.car.accel * 0.8 * max(0., remaining))
        tv = 0. if abs(err) > self.turn_first else min(vmax, stop_speed) * math.cos(err)
        return tv, w


# ---------------------------------------------------------------- car + perception
@dataclass
class Car:
    name: str
    cfg: CarConfig
    pose: tuple = (0., 0., 0.)
    v: float = 0.
    w: float = 0.
    active: bool = True
    trail: list = field(default_factory=list)

    def step(self, target_v, curvature, dt, target_w=None):
        cfg = self.cfg
        dv = max(-cfg.accel * dt, min(cfg.accel * dt, target_v - self.v))
        self.v += dv
        if cfg.drive == 'diff':
            tw = self.v * curvature if target_w is None else target_w
            tw = max(-cfg.max_yaw_rate, min(cfg.max_yaw_rate, tw))
            self.w += max(-cfg.yaw_accel * dt, min(cfg.yaw_accel * dt, tw - self.w))
            excess = abs(self.v) + abs(self.w) * cfg.track / 2 - cfg.max_speed   # outer wheel at its limit
            if excess > 0:
                self.v = math.copysign(max(0., abs(self.v) - excess), self.v)
            if abs(self.v * self.w) > cfg.lat_accel:                              # grip
                self.v = math.copysign(cfg.lat_accel / abs(self.w), self.v)
        else:
            if cfg.grip_accel and abs(curvature) > 1e-6:
                vcap = math.sqrt(cfg.grip_accel / abs(curvature))
                self.v = max(-vcap, min(vcap, self.v))
            self.w = self.v * curvature
        x, y, yaw = self.pose
        yaw2 = wrap(yaw + self.w * dt)
        mid = yaw + self.w * dt / 2
        self.pose = (x + self.v * math.cos(mid) * dt, y + self.v * math.sin(mid) * dt, yaw2)

    def footprint(self, pose=None):
        return corners(pose or self.pose, self.cfg.length, self.cfg.width)


class Tracker:
    """What one car's LiDAR tracker reports about the world (other car + blocks)."""

    def __init__(self, rng, cfg: MatchConfig, sensors=()):
        self.rng = rng
        self.cfg = cfg
        self.sensors = tuple(sensors) or (Sensor(cfg.lidar_range, 360.),)
        self.confirm_s = max(s.confirm_s for s in self.sensors)
        self.in_view_since = {}
        self.history = {}
        self.moving_since = {}

    def visible(self, a, b, occluders, footprint=None, heading=0.):
        """b is seen if its centre or any footprint corner has a clear ray inside a sensor's range and field of
        view (LiDAR-like; a camera is treated the same way, so it does not see over cover either)."""
        for p in [b] + (footprint or []):
            dist = math.hypot(p[0] - a[0], p[1] - a[1])
            for sn in self.sensors:
                if dist > sn.range:
                    continue
                if sn.fov_deg < 360 and abs(wrap(math.atan2(p[1] - a[1], p[0] - a[0]) - heading)) > math.radians(sn.fov_deg) / 2:
                    continue
                if not any(seg_hits_box(a, p, box) for box in occluders):
                    return True
        return False

    def observe(self, now, me, other, posts, blocks, include_blocks):
        tracks = []
        occluders = posts + blocks
        seen = other.active and self.visible(me.pose[:2], other.pose[:2], occluders, other.footprint(), me.pose[2])
        if seen:
            self.in_view_since.setdefault(other.name, now)
        else:
            self.in_view_since.pop(other.name, None)
        if seen and now - self.in_view_since[other.name] >= self.confirm_s - 1e-9:
            n = self.cfg.track_noise
            x, y = other.pose[0] + self.rng.gauss(0, n), other.pose[1] + self.rng.gauss(0, n)
            hist = self.history.setdefault(other.name, [])
            hist.append((now, x, y))
            hist[:] = [h for h in hist if now - h[0] <= 0.5]
            vx = vy = 0.
            if len(hist) >= 3 and hist[-1][0] > hist[0][0]:
                span = hist[-1][0] - hist[0][0]
                vx, vy = (hist[-1][1] - hist[0][1]) / span, (hist[-1][2] - hist[0][2]) / span
            if math.hypot(vx, vy) > 0.05:
                self.moving_since.setdefault(other.name, now)
            else:
                self.moving_since.pop(other.name, None)
            moving_for = now - self.moving_since.get(other.name, now)
            tracks.append(Track(other.name, x, y, vx, vy, seen=now, yaw=other.pose[2],
                                length=other.cfg.length, width=other.cfg.width, moving_for=moving_for))
        else:
            self.history.pop(other.name, None)
            self.moving_since.pop(other.name, None)
        if include_blocks:
            for i, b in enumerate(blocks):
                if self.visible(me.pose[:2], b[:2], posts + [o for o in blocks if o is not b]):
                    tracks.append(Track(f'block{i}', b[0], b[1], seen=now, yaw=b[2], length=b[3], width=b[4],
                                        grey_block=True))
        return tracks


class ScanTracker:
    """One car's LiDAR (simulated scan) + the real robot_perception clustering and Kalman tracker."""

    def __init__(self, rng, cfg: MatchConfig, car: CarConfig, posts, range_m=None, fov_deg=None, see_over=False):
        self.rng, self.cfg, self.car = rng, cfg, car
        self.see_over = see_over    # sensor above 8 in: a car behind a post / block still returns (its upper part)
        self.range = cfg.lidar_range if range_m is None else range_m
        self.fov_deg = car.lidar_fov_deg if fov_deg is None else fov_deg
        self.step = math.radians(cfg.lidar_step_deg)
        self.n_rays = int(round(math.radians(self.fov_deg) / self.step))
        self.tracker = tracking.Tracker(posts=[{'center': p[:2], 'width_m': p[3], 'depth_m': p[4]} for p in posts])
        self.next_scan = -1.
        self.tracks = []
        self.points = []          # last scan returns [(x, y, label)] (for videos)

    def sensor(self, pose):
        off = self.car.lidar_offset
        return (pose[0] + off * math.cos(pose[2]), pose[1] + off * math.sin(pose[2]))

    def scan(self, pose, objects):
        """Returns in scan order: [(x, y, range, label)] for rays that hit something within range."""
        o = self.sensor(pose)
        fov = math.radians(self.fov_deg)
        start = pose[2] - fov / 2 if fov < 2 * math.pi - 1e-6 else pose[2] - math.pi
        rays = {}
        for box, label in objects:
            if math.hypot(box[0] - o[0], box[1] - o[1]) - math.hypot(box[3], box[4]) / 2 > self.range:
                continue
            ac, half, _ = angular_span(o, box)
            k0 = math.ceil(((ac - half - start) % (2 * math.pi)) / self.step)
            for k in range(k0, k0 + int(2 * half / self.step) + 2):
                k %= int(round(2 * math.pi / self.step))
                if k < self.n_rays:
                    rays.setdefault(k, []).append((box, label))
        out = []
        for k in sorted(rays):
            a = start + k * self.step
            u = (math.cos(a), math.sin(a))
            best = None
            for box, label in rays[k]:
                t = ray_t(o, u, box)
                if t is not None and (best is None or t < best[0] or (self.see_over and label == 'car')):
                    best = (t, label)
                    if self.see_over and label == 'car':
                        break
            if best is None:
                continue
            r = best[0] + self.rng.gauss(0, self.cfg.range_noise)
            if r <= self.range:
                out.append((o[0] + r * u[0], o[1] + r * u[1], r, best[1]))
        return out

    def blobs(self, pts):
        """robot_perception.tracking.cluster() with the same rules, keeping each blob's majority label."""
        groups, cur = [], []
        for p in pts:
            if cur:
                q = cur[-1]
                gap = max(0.12, 3.0 * p[2] * self.step)
                if math.hypot(p[0] - q[0], p[1] - q[1]) > gap:
                    groups.append(cur)
                    cur = []
            cur.append(p)
        if cur:
            groups.append(cur)
        out = []
        for g in groups:
            if len(g) < 3:
                continue
            f = tracking.shape([(p[0], p[1]) for p in g])
            if max(f['length'], f['width']) <= 1.2:
                labels = [p[3] for p in g]
                f['label'] = max(set(labels), key=labels.count)
                out.append(f)
        return out

    def observe(self, now, me, other, posts, blocks, include_blocks):
        if now + 1e-9 >= self.next_scan:
            self.next_scan = now + 1. / self.cfg.lidar_hz
            objects = [(p, 'post') for p in posts] + [(b, 'block') for b in blocks]
            if other.active:
                objects.append(((*other.pose, other.cfg.length, other.cfg.width), 'car'))
            pts = self.scan(me.pose, objects)
            self.points = [(p[0], p[1], p[3]) for p in pts]
            self.tracker.update(now, self.blobs(pts))
            label = {tr.id: tr.blob.get('label') for tr in self.tracker.tracks}
            self.tracks = []
            for d in self.tracker.outputs():
                lab = label.get(d['id'])
                if lab == 'post':
                    d['known_post'] = True
                if lab == 'block':
                    if not include_blocks:
                        continue
                    d['grey_block'] = True
                self.tracks.append(Track(**d))
        return self.tracks


class MultiScanTracker:
    """One ScanTracker per sensor (e.g. a low LiDAR + a high camera that sees over cover). The first sensor gives
    the posts and blocks; the other car comes from the first sensor that reports it (ids of later sensors get a
    prefix so the strategy never sees two ids for one car at once)."""

    def __init__(self, trackers):
        self.trackers = list(trackers)
        self.points = []

    def observe(self, now, me, other, posts, blocks, include_blocks):
        out, car = [], False
        for i, tr in enumerate(self.trackers):
            for t in tr.observe(now, me, other, posts, blocks, include_blocks):
                if t.known_post or t.grey_block:
                    if i == 0:
                        out.append(t)
                elif not car or i == 0:
                    out.append(t if i == 0 else replace(t, id=f's{i}:{t.id}'))
            car = car or any(not (t.known_post or t.grey_block) for t in out)
        self.points = [p for tr in self.trackers for p in tr.points]
        return out


@dataclass
class RearCamConfig:
    """Our rear camera as a chaser detector (EVADER_TUNING_LOG.md v9 step 1). Geometry is measured
    (johnny/config/camera_geometry.json, J19); the detector numbers are guesses until the step 1 bench test.

    Range comes from the image row where the opponent's lowest visible edge meets the ground: r = h / tan(depression).
    One row near 5 m is ~0.25 m of range, so the error grows with range squared; the car's own pitch on grass shifts
    the horizon and adds a slowly varying error on top."""
    fov_deg: float = 72.            # horizontal (focal 438 px over 640 px)
    lens_x: float = -0.11           # m, behind the car centre
    height: float = 0.205           # m, lens above the ground
    focal_v_px: float = 499.
    min_range: float = 0.40         # m: closer, the ground contact is below the bottom row (range reported as this)
    range_m: float = 5.             # m: farther, the ground-row range is not trusted and nothing is reported
    hz: float = 15.                 # detector frame rate
    latency_s: float = 0.1          # image stamp -> track available
    p_detect: float = 0.9           # per frame
    confirm_frames: int = 2         # consecutive detections before a track is reported
    lost_s: float = 0.3             # no detection this long: track dropped (velocity history reset)
    row_sigma_px: float = 1.5       # bottom-edge row error per frame (detection + quantisation)
    pitch_sigma_deg: float = 0.3    # own-car pitch on grass, Gauss-Markov
    pitch_tau_s: float = 0.5
    bearing_sigma_deg: float = 1.
    clearance_m: float = 0.02       # opponent body bottom above the ground: range reads long by h / (h - c)
    half_depth_m: float = 0.15      # added to the near-face range to place the track at the opponent's centre
    vel_window_s: float = 0.5       # velocity = least-squares slope of the positions in this window


class RearCamera:
    """Our car's rear camera seeing the other car. Blocks and posts occlude (the lens is at block height, so it does
    not see the ground behind a block). Reports at most one Track (id 'rearcam') with a regression velocity."""

    def __init__(self, rng, cfg: RearCamConfig):
        self.rng, self.cfg = rng, cfg
        self.next_frame = -1.
        self.pitch = 0.
        self.pending = []         # (stamp, x, y) measured, not yet delivered (latency)
        self.hist = []            # delivered (stamp, x, y) of the current track
        self.run = 0              # consecutive detections
        self.last_det = -math.inf
        self.moving_since = None
        self.detections = 0       # frames with a detection (diagnostics)

    def lens(self, pose):
        c = self.cfg
        return (pose[0] + c.lens_x * math.cos(pose[2]), pose[1] + c.lens_x * math.sin(pose[2]))

    def measure(self, pose, other, occluders):
        """One frame: (x, y) of the other car's estimated centre in the world, or None."""
        c = self.cfg
        o = self.lens(pose)
        back = wrap(pose[2] + math.pi)
        box = (*other.pose, other.cfg.length, other.cfg.width)
        fp = other.footprint()
        pts = [other.pose[:2]] + fp + [((fp[i][0] + fp[i - 1][0]) / 2, (fp[i][1] + fp[i - 1][1]) / 2) for i in range(4)]
        vis = []
        for p in pts:
            b = math.atan2(p[1] - o[1], p[0] - o[0])
            if abs(wrap(b - back)) <= math.radians(c.fov_deg) / 2 and \
                    not any(seg_hits_box(o, p, ob) for ob in occluders):
                vis.append(b)
        if not vis:
            return None
        ref = vis[0]
        bearing = ref + sum(wrap(b - ref) for b in vis) / len(vis)
        u = (math.cos(bearing), math.sin(bearing))
        r = ray_t(o, u, box)
        if r is None:
            r = min(math.hypot(p[0] - o[0], p[1] - o[1]) for p in pts)
        if r > 1.6 * c.range_m or self.rng.random() > c.p_detect:
            return None
        h = c.height
        if r < c.min_range:
            r_est = c.min_range
        else:
            dep = math.atan2(h - c.clearance_m, r) + self.rng.gauss(0, c.row_sigma_px) / c.focal_v_px + self.pitch
            if dep <= math.radians(.5):
                return None   # at or above the horizon: no range
            r_est = max(c.min_range, h / math.tan(dep))
        if r_est > c.range_m:
            return None
        b = bearing + math.radians(self.rng.gauss(0, c.bearing_sigma_deg))
        d = r_est + c.half_depth_m
        return o[0] + d * math.cos(b), o[1] + d * math.sin(b)

    def observe(self, now, me, other, occluders):
        c = self.cfg
        if now + 1e-9 >= self.next_frame:
            dt = 1. / c.hz
            self.next_frame = now + dt
            a = math.exp(-dt / c.pitch_tau_s)
            self.pitch = a * self.pitch + math.sqrt(1 - a * a) * math.radians(c.pitch_sigma_deg) * self.rng.gauss(0, 1)
            m = self.measure(me.pose, other, occluders) if other.active else None
            if m is None:
                self.run = 0
            else:
                self.run += 1
                self.detections += 1
                self.last_det = now
                if self.run >= c.confirm_frames:
                    self.pending.append((now, *m))
        while self.pending and self.pending[0][0] <= now - c.latency_s + 1e-9:
            self.hist.append(self.pending.pop(0))
        if now - self.last_det > c.lost_s:
            self.hist, self.pending, self.moving_since = [], [], None
        if not self.hist:
            return []
        self.hist[:] = [h for h in self.hist if self.hist[-1][0] - h[0] <= c.vel_window_s + 1e-9]
        t, x, y = self.hist[-1]
        vx = vy = 0.
        if len(self.hist) >= 3:
            n = len(self.hist)
            tm = sum(h[0] for h in self.hist) / n
            stt = sum((h[0] - tm) ** 2 for h in self.hist)
            if stt > 1e-9:
                vx = sum((h[0] - tm) * h[1] for h in self.hist) / stt
                vy = sum((h[0] - tm) * h[2] for h in self.hist) / stt
        if math.hypot(vx, vy) > .05:
            self.moving_since = self.moving_since if self.moving_since is not None else now
        else:
            self.moving_since = None
        return [Track('rearcam', x, y, vx, vy, seen=t, yaw=math.atan2(vy, vx), length=.3, width=.3,
                      moving_for=0. if self.moving_since is None else now - self.moving_since)]


class DiffEvader(Evader):
    """Our Evader's decisions driven by a differential-drive robot: it turns in place, so it never reverses out of
    its hide first (FLEE starts straight on a route). A competent opponent: a cinder block it sees is placed with its
    true footprint (our tracker gives one face only: thin and pulled toward the viewer), so the Hunter is not
    credited with wins from the opponent driving into a block."""
    true_blocks = ()

    def nose_blocked(self, pose, length=.8, inflate=.2):
        return False

    def add_scanned_covers(self, tracks, pose=None):
        for t in tracks:
            if t.grey_block:
                b = min(self.true_blocks, key=lambda b: math.hypot(b[0] - t.x, b[1] - t.y), default=None)
                if b is not None and math.hypot(b[0] - t.x, b[1] - t.y) < .5:
                    self.scanned[t.id] = tuple(b)


# ---------------------------------------------------------------- the match
@dataclass
class Frame:
    t: float
    hunter: tuple | None
    evader: tuple
    hunter_state: str
    evader_state: str
    hunter_goal: tuple | None
    evader_goal: tuple | None
    hunter_sees: bool
    evader_sees: bool
    shots: int


class Match:
    def __init__(self, cfg: MatchConfig | None = None, hunter_factory=None, evader_factory=None):
        self.cfg = cfg = cfg or MatchConfig()
        self.rng = random.Random(cfg.seed)
        self.posts, self.blocks = make_field(self.rng, cfg.n_blocks)
        self.layout = None
        if cfg.block_layout != 'random':
            self.layout, self.blocks = announced_blocks(cfg.block_layout, cfg.seed)
            cfg.evader_scans = False
        self.obstacles = self.posts + self.blocks
        # Same constructor arguments as event_node.py (posts + grey blocks as cover; fixed search tour).
        # Covers as (x, y, yaw, length, width); the Evader also accepts bare (x, y) as event_node.py sends today.
        # The Evader's map has each post as one solid box (it hides behind posts, not in them, unless it is given
        # the pockets: pocket_hide).
        solid = [post_solid(sx * POST_XY, sy * POST_XY) for sx in (1, -1) for sy in (1, -1)]
        covers = solid + ([] if cfg.evader_scans else [tuple(b) for b in self.blocks])
        ekw = dict(cfg.evader_kwargs)
        if ekw.get('pocket_hide'):
            ekw.setdefault('pockets', post_pockets())
        if evader_factory is None and cfg.evader_model in opponents.FRIDAY:
            # CoppeliaSim Friday scripted Evader twin: diff drive 1.0 m/s, 2.5 rad/s, 360 deg; 30 cm = both cars
            # see each other over the cover (as the 0.28 m opponent sensor and our LiDAR do in CoppeliaSim).
            cfg.evader = diff_car()
            cfg.evader.max_speed, cfg.evader.max_yaw_rate = 1., 2.5
            cfg.evader_tall = cfg.hunter_tall = cfg.evader_model == 'friday30'
            sm = opponents.FridayEvader(cfg.seed)
            evader_factory = lambda covers: sm  # noqa: E731
        if evader_factory is None and cfg.evader_model in opponents.LEAGUE:
            # Scripted opponent: knows the field (posts and blocks). Its own rng (the field stays the same), drawn per
            # seed, block count and LiDAR range, so each bench cell meets a different opponent.
            def car_config(drive, speed):
                c = diff_car() if drive == 'diff' else CarConfig()
                c.max_speed, c.accel = speed, max(c.accel, speed)
                return c
            sm, cfg.evader = opponents.league_opponent(cfg.evader_model, solid + [tuple(b) for b in self.blocks],
                                                       random.Random(f'opp/{cfg.seed}/{cfg.n_blocks}/{cfg.lidar_range:g}'), car_config)
            evader_factory = lambda covers: sm  # noqa: E731
        if cfg.evader_model in ('diff', 'diff_post') and cfg.evader.drive != 'diff':
            cfg.evader = diff_car()
        if evader_factory is None and cfg.evader_model != 'ours':
            if cfg.evader_model == 'diff_post':
                ekw.setdefault('max_escape', 40.)
            evader_factory = lambda covers: DiffEvader(covers, **ekw)  # noqa: E731
        self.evader_sm = (evader_factory or (lambda covers: Evader(covers, **ekw)))(covers)
        if isinstance(self.evader_sm, DiffEvader):
            self.evader_sm.true_blocks = [tuple(b) for b in self.blocks]
        points = hunter_search_points(cfg.hunter_style, random.Random(cfg.seed + 7919))
        self.hunter_sm = (hunter_factory or (lambda car: Hunter(**({} if points is None else {'search_points': points}), length=car.length,
                                                                width=car.width)))(cfg.hunter)
        # Hunter sensor: hunter_sensors (opponent profiles) or a LiDAR of lidar_range with the car's field of view.
        sens = cfg.hunter_sensors
        h_range = max(s.range for s in sens) if sens else cfg.lidar_range
        h_fov = max(s.fov_deg for s in sens) if sens else cfg.hunter.lidar_fov_deg
        # What event_node gives the Hunter: the posts file and its own LiDAR's range / field of view / mount.
        if hasattr(self.hunter_sm, 'covers') and not self.hunter_sm.covers:
            self.hunter_sm.covers = [tuple(p) for p in self.posts]
        for k, v in (('sensor_range', h_range), ('sensor_fov', math.radians(h_fov)),
                     ('sensor_offset', cfg.hunter.lidar_offset)):
            if hasattr(self.hunter_sm, k):
                setattr(self.hunter_sm, k, v)
        if cfg.hunter_memory:
            self.hunter_sm = MemoryHunter(self.hunter_sm)
        if cfg.overblock_ambush:
            self.hunter_sm = AmbushHunter(self.hunter_sm, self.blocks, behind_m=cfg.overblock_behind_m)
        self.evader = Car('evader', cfg.evader)
        self.hunter = Car('hunter', cfg.hunter, active=False)
        self.nav = {n: (DiffFollower if c.drive == 'diff' else GoalFollower)(c)
                    for n, c in (('evader', cfg.evader), ('hunter', cfg.hunter))}
        if cfg.sensing == 'scan':
            if sens and any(s.see_over is not None for s in sens):
                hunter_tr = MultiScanTracker(
                    ScanTracker(self.rng, cfg, cfg.hunter, self.posts, range_m=s.range, fov_deg=s.fov_deg,
                                see_over=cfg.hunter_tall if s.see_over is None else s.see_over) for s in sens)
            else:
                hunter_tr = ScanTracker(self.rng, cfg, cfg.hunter, self.posts, range_m=h_range, fov_deg=h_fov,
                                        see_over=cfg.hunter_tall)
            self.trackers = {'evader': ScanTracker(self.rng, cfg, cfg.evader, self.posts, see_over=cfg.evader_tall),
                             'hunter': hunter_tr}
        else:
            self.trackers = {'evader': Tracker(self.rng, cfg), 'hunter': Tracker(self.rng, cfg, cfg.hunter_sensors)}
        # Own rng, so switching the camera on leaves every other noise stream of the seed unchanged.
        self.rear_cam = (RearCamera(random.Random(f'rearcam/{cfg.seed}'), cfg.rear_cam)
                         if cfg.rear_cam is not None and cfg.sensing == 'scan' and cfg.evader_model == 'ours' else None)
        self.t = 0.
        self.hit = False
        self.shots = []          # (t, gap, los, valid)
        self.events = []         # (t, text)
        self.result = None
        self.frames: list[Frame] = []
        self.state = {'evader': 'DEPLOY', 'hunter': '-'}
        self.goal = {'evader': None, 'hunter': None}
        self.sees = {'evader': False, 'hunter': False}
        self.last_tracks = {'evader': [], 'hunter': []}
        self.beep_until = -1.
        self.contacts = 0
        self.contacts_by = {}
        self.discovered = None   # time the Hunter first went for a visible Evader
        self.cam = None if cfg.overblock_cam is None else OverBlockCamera(
            cfg.overblock_cam, parallax_m=cfg.overblock_parallax_m, spawn_s=cfg.hunter_spawn_s)
        self.violation = None
        self.fused = None
        if cfg.evader_cameras:
            from camsim import FusedSensing
            self.fused = FusedSensing(cfg.seed, target_tall=cfg.hunter_tall)
        self.hunter_cam = self.hunter_gate = None
        self.hunter_cam_tracks = 0          # Hunter ticks on which a camera-gate track was added
        if cfg.hunter_cameras is not None:
            from camsim import CameraSim
            from robot_perception.camera_gate import CameraGate
            ck = dict(cfg.hunter_cameras)
            gk = ck.pop('gate', {})
            # Own rng: the LiDAR noise and every other stream of the seed stay the same with cameras on or off.
            self.hunter_cam = CameraSim(random.Random(f'huntercam/{cfg.seed}'), **ck)
            # Known boxes as the car's game_adapter gives them: the four U posts + the announced blocks.
            self.hunter_gate = CameraGate([tuple(b) for b in self.obstacles], **gk)

    # referee helpers
    def los(self, a, b):
        return not any(seg_hits_box(a, b, box) for box in self.obstacles)

    def gap(self):
        return exterior_gap(self.hunter.footprint(), self.evader.footprint())

    def log(self, text):
        self.events.append((round(self.t, 2), text))

    def _strategy(self, name, car, sm, other):
        tracks = self.trackers[name].observe(self.t, car, other, self.posts, self.blocks,
                                             include_blocks=(self.cfg.hunter_sees_blocks if name == 'hunter' else self.cfg.evader_scans))
        if name == 'evader' and self.fused is not None:
            tracks = self.fused.observe(self.t, car, other, tracks, self.obstacles, seg_hits_box)
        if name == 'hunter' and self.cam is not None:
            cam = self.cam.update(self.t, car, other, self.posts, self.blocks)
            if cam is not None and not any(not tr.grey_block and not tr.known_post for tr in tracks):
                tracks = list(tracks) + [cam]
        if name == 'hunter' and self.hunter_gate is not None:
            dets = self.hunter_cam.observe(self.t, car, other, self.obstacles, seg_hits_box)
            cam = self.hunter_gate.update(self.t, car.pose, tracks, dets)
            if cam:
                self.hunter_cam_tracks += 1
                tracks = list(tracks) + [Track(**c) for c in cam]
        if name == 'evader' and self.rear_cam is not None:
            tracks = tracks + self.rear_cam.observe(self.t, car, other, self.obstacles)
        self.sees[name] = any(not tr.grey_block and not tr.known_post for tr in tracks)
        self.last_tracks[name] = tracks
        o = Observation(now=self.t, pose=car.pose, tracks=tracks, hit_confirmed=self.hit,
                        line_of_sight=self.los, linear_speed_mps=car.v, angular_speed_rps=car.w)
        d = sm.tick(o)
        if d.state != self.state[name]:
            self.log(f'{name}: {self.state[name]} -> {d.state}' + (f' ({d.result})' if d.result else ''))
            self.state[name] = d.state
        return d

    def _drive(self, name, car, d):
        nav = self.nav[name]
        if d.velocity is not None or d.state == 'DONE':
            nav.set_goal(None)
            self.goal[name] = None
            vx, wz = d.velocity if d.velocity is not None and d.state != 'DONE' else (0., 0.)
            if car.cfg.drive == 'diff':
                tv, k, tw = vx, 0., wz
            else:   # direct command (e.g. reverse out of a hide), curvature within full lock
                kmax = 1 / car.cfg.min_turn_radius
                tv, k, tw = vx, (max(-kmax, min(kmax, wz / vx)) if abs(vx) > 1e-3 else 0.), None
        else:
            g = d.goal
            if g is not None:
                m = BOUND - 0.5  # geofence on for all of Event 3
                g = (max(-m, min(m, g[0])), max(-m, min(m, g[1])), *g[2:])
            nav.set_goal(g)
            self.goal[name] = g
            limit = d.speed_limit
            if limit is None and name == 'evader':
                limit = self.cfg.evader_default_speed_limit
            tv, k = nav.command(car.pose, car.v, limit, self.obstacles)
            tw = k if car.cfg.drive == 'diff' else None   # DiffFollower returns (v, w)
            k = 0. if car.cfg.drive == 'diff' else k
        before = car.pose
        car.step(tv, k, self.cfg.dt, target_w=tw if car.cfg.drive == 'diff' else None)
        hit_obstacle = any(any(point_in_box(c, box) for c in car.footprint()) for box in self.obstacles)
        hit_car = self.hunter.active and self.evader.active and self.gap() == 0.
        if hit_obstacle or hit_car:
            car.pose, car.v = before, 0.
            self.contacts += 1
            self.contacts_by[name] = self.contacts_by.get(name, 0) + 1
            # Nav2 backup-recovery stand-in: reverse a little and replan (forward contact only).
            if tv >= 0 and nav.reverse_left <= 0:
                nav.reverse_left, nav.path = 0.5, []
            elif tv < 0:
                nav.reverse_left, nav.path = 0., []

    def step(self):
        cfg = self.cfg
        if not self.hunter.active and self.t >= cfg.hunter_spawn_s:
            self.hunter.active = True
            if cfg.hunter_spawn_yaw is None:
                yaw = random.Random(cfg.seed * 101 + 3).uniform(-math.pi, math.pi)
            else:
                yaw = float(cfg.hunter_spawn_yaw)
            self.hunter.pose = (*self.hunter.pose[:2], yaw)
            self.log(f'hunter: placed at origin, yaw {math.degrees(yaw):.0f} deg')
        de = self._strategy('evader', self.evader, self.evader_sm, self.hunter)
        dh = self._strategy('hunter', self.hunter, self.hunter_sm, self.evader) if self.hunter.active else None
        if dh is not None and dh.beep_s > 0:
            gap, los = self.gap(), self.los(self.hunter.pose[:2], self.evader.pose[:2])
            valid = gap < SHOT_RANGE and los
            self.shots.append((self.t, gap, los, valid))
            self.beep_until = self.t + dh.beep_s
            self.log(f'hunter: SHOT {len(self.shots)} gap {gap:.2f} m los={los} -> {"HIT" if valid else "miss"}')
            if valid:
                self.hit = True
        if self.discovered is None and getattr(self.evader_sm, 'discovered_s', None) is not None:
            self.discovered = self.evader_sm.discovered_s     # the opponent's own discovery (FridayEvader)
            self.log('referee: evader discovered (opponent saw the Hunter closing)')
        if self.discovered is None and self.sees['hunter'] and self.state['hunter'] in ('INTERCEPT', 'SHOOT', 'SHOT_WAIT'):
            self.discovered = self.t
            self.log('referee: evader discovered')
        self._drive('evader', self.evader, de)
        self.check_rules()
        if dh is not None:
            self._drive('hunter', self.hunter, dh)
        self.frames.append(Frame(self.t, self.hunter.pose if self.hunter.active else None, self.evader.pose,
                                 self.state['hunter'], self.state['evader'], self.goal['hunter'],
                                 self.goal['evader'], self.sees['hunter'], self.sees['evader'], len(self.shots)))
        self.t = round(self.t + cfg.dt, 6)
        self.result = self.referee()
        return self.result

    def check_rules(self):
        """Evader rules (STRATEGY.md section 1): one zone at 1:00, stationary 1 min from arrival unless discovered,
        leave within 1 min after the stationary minute unless discovered. Arrival = the state machine's own."""
        if not self.cfg.rule_checks or self.violation:
            return
        arrive = self.evader_sm.arrive
        if abs(self.t - self.cfg.hunter_spawn_s) < self.cfg.dt / 2:
            fp = self.evader.footprint()
            if arrive is None or len({(c[0] > 0, c[1] > 0) for c in fp}) != 1:
                self.violation = 'evader_not_deployed_in_one_zone'
        if arrive is not None and self.discovered is None:
            if self.t < arrive + 60 and abs(self.evader.v) > 0.05:
                self.violation = 'evader_moved_in_stationary_minute'
            if self.t > arrive + 120 and self.evader_sm.state in ('HIDE', 'DEPLOY'):
                self.violation = 'evader_left_late'
        if self.violation:
            self.log(f'referee: RULE {self.violation}')

    def referee(self):
        """Independent of the state machines' own DONE results."""
        if self.hit:
            return 'hunter_wins_hit'
        if self.violation:
            return 'hunter_wins_rule_' + self.violation
        for car in (self.evader, self.hunter):
            if car.active and any(max(abs(c[0]), abs(c[1])) > BOUND for c in car.footprint()):
                return f'{car.name}_out_of_bounds'
        if self.hunter.active and self.evader_sm.state == 'FLEE':
            sx, sy = self.evader_sm.home
            if any(c[0] * sx < 0 and c[1] * sy < 0 for c in self.evader.footprint()):
                return 'evader_wins_extracted'
        if self.t >= self.cfg.duration:
            return 'hunter_wins_timeout'
        if len(self.shots) >= 3 and self.t - self.shots[-1][0] > 0.5:
            return 'evader_wins_three_misses'
        return None

    def run(self):
        while self.result is None:
            self.step()
        self.log(f'RESULT {self.result}')
        return self.result


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--blocks', type=int, default=3)
    ap.add_argument('--hunter', default='tour', choices=HUNTER_STYLES + ('spiral',))
    ap.add_argument('--lidar', type=float, default=10.)
    a = ap.parse_args()
    m = Match(MatchConfig(seed=a.seed, n_blocks=a.blocks, hunter_style=a.hunter, lidar_range=a.lidar))
    m.run()
    for t, e in m.events:
        print(f'{t:7.2f}  {e}')
    print(f'contacts {m.contacts}, hide {tuple(round(v, 2) for v in m.evader_sm.hide)}')


if __name__ == '__main__':
    main()
