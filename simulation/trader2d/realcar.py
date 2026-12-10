"""trader2d with the real car's imperfections: can the Trader dock on Friday with what the car really has?

trader2d.py gives the Trader a perfect pose and oracle tags and drives an ideal car. The real car (2026-12-08) has:
- no tag detector: game_core sent tags={}. New: robot_perception/post_fit.py fits the known U-post outline to the
  LiDAR scan (PostLocalizer) and fills the same tag fields;
- odometry-only pose in the map (map -> odom is static at the start pose; wheel scale error, gyro-only heading
  drift). New: PostLocalizer corrects map -> odom from every good post fit;
- open-loop throttle: a 0.08 m/s request gets the 15 % minimum throttle = ~0.22 m/s on grass (drive_model.py);
  steering lag (J6 0.21 s), command latency, LiDAR at 10 Hz with ~0.1 s latency.

Switches (RealCarConfig): `plant` (the drive), `pose` (odometry drift), `fit` (LiDAR fit tags instead of the oracle),
`localize` (post-fit map correction; the fit's tags come from the corrected pose, so `fit` needs it). MODES below:
oracle = trader2d as is; plant = drive only; drift = odometry drift with oracle tags and no fix; all = Friday's car.

    python simulation/trader2d/realcar.py --seeds 20                  # oracle vs real car, side by side
    python simulation/trader2d/realcar.py --seed 3 -v --modes all     # one heat, state log
"""
from __future__ import annotations

import argparse
import collections
import math
import multiprocessing as mp
import os
import random
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'robot_perception'))
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'robot_navigation'))
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'robot_hardware'))
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'robot_bringup'))

import trader2d  # noqa: E402
from trader2d import POSTS, SIZE, TraderConfig, TraderRun  # noqa: E402
from robot_navigation.goal_follower import Follower, FollowerConfig, field_obstacles  # noqa: E402
from robot_navigation.trader import PRESTAGE_HEADING_SIMPLE_RAD  # noqa: E402
from robot_navigation.pass_planner import FRIDAY_V5, CrabDodge, PassConfig, PassPlanner  # noqa: E402
from robot_perception.post_fit import PostLocalizer, compose, invert, simulate_scan, wrap  # noqa: E402
from robot_hardware.safety import SafetyReflex  # noqa: E402
from robot_bringup.game_core import GameCore  # noqa: E402

def _car_crab_lock_deg():
    """The car's crab lock: the smaller side of base_node's /drive/status crab_lock_deg (drive_model.crab_locks_deg:
    drive_setup crab_locks_deg, else the travel direction with the J40b rear scales from the geometry lock)."""
    import json
    from robot_hardware.drive_model import CRAB_REAR_SCALES, crab_locks_deg
    cfg = ROOT / 'johnny' / 'config'
    try:
        lock = math.radians(float(json.loads((cfg / 'robot_geometry.json').read_text())['steering_lock_angle_deg']))
    except (OSError, ValueError, KeyError, TypeError):
        lock = math.radians(15.84)
    try:
        setup = json.loads((cfg / 'drive_setup.json').read_text())
    except (OSError, ValueError):
        setup = {}
    return min(crab_locks_deg(setup, lock, CRAB_REAR_SCALES))   # = base_node's /drive/status crab_lock_deg [right, left]


CRAB_LOCK_DEG = _car_crab_lock_deg()
LOCK_TAN = math.tan(math.radians(CRAB_LOCK_DEG))
GRASS_MIN_MPS = .216      # drive_model: speed_for(min_moving_throttle 0.15) on grass (0.5 -> 0.72 m/s, linear)


@dataclass
class RealCarConfig:
    plant: bool = True              # minimum throttle, steering lag, command latency
    pose: bool = True               # Trader / navigation see odometry (drifting), not the truth
    fit: bool = True                # tags from the LiDAR post fit (else the oracle, on the believed pose)
    localize: bool = True           # post fits correct map -> odom
    localize_nav: bool = True       # the Trader / follower see the corrected pose (game_car.launch post_localize:=true).
                                    # False = the car with post_localize:=false: the adapter's PostLocalizer still
                                    # corrects its own map pose for the tags, but TF map -> odom stays the static start
    trader: dict = field(default_factory=dict)  # TradingPost overrides, e.g. perception_wait_s=None (wait forever, before 12-09)
    loc: dict = field(default_factory=dict)   # PostLocalizer overrides (fix_min_inliers, fix_max_turn_rad_s, fix_gate_*)
    min_speed: float = GRASS_MIN_MPS   # any request 0.05 .. min_speed becomes min_speed (open-loop 15 % throttle)
    stall_speed: float = 0.         # requests below this do not move the car at all (15 % stalls on grass?)
    steer_lag_s: float = .21        # first-order curvature lag (J6)
    crab_gain: float = 1.0          # realised sideways travel per commanded vy (J40 will measure; 1 = the kinematic tan(lock))
    crab_drift_deg_per_4m: tuple | None = None   # J40 (James): open-loop crab does not hold heading, 3.5-44 deg drift; each
                                    # crab episode gets a random-sign rate in this range (deg per 4 m of travel); the planner's
                                    # own heading hold (and base_node's coming closed-loop hold) fights it
    crab_hold: tuple | None = None  # base_node crab_hold (0d6a6ad): IMU P-hold on the heading during a crab, (kp 1/s, cap rad/s) = (2., .6)
    pass_planner: dict | None = None  # robot_navigation.pass_planner.PassConfig overrides; None = off (the car today)
 
    tracker_pos_noise_m: float = 0.  # tracker position noise per frame, 1 sigma (T2 re-review: 2-3 cm), own RNG stream
    rival_stop_share: float = 0.     # this share of the scripted traders' driving segments get a 2-5 s stop half way
                                    # (differential-drive rivals: straight / turn in place / stop; own RNG stream)
    car_dodge: bool = False         # True: the car's goal_follower glue (pass_planner.CrabDodge: confirmed moving tracks,
                                    # clutter filter, every staging point, the car's crab lock) instead of the bench stand-in
    cmd_delay_steps: int = 2        # 2 x 40 ms command path (event_node -> base node -> MCU)
    odo_scale: float = 1.03         # wheel odometry reads 3 % long (grass slip)
    yaw_scale: float = 1.02         # gyro scale error
    gyro_bias_dpm: float = 2.       # heading drift, deg per minute (FW10 gyro-only BNO055; not measured)
    scan_hz: float = 10.
    scan_latency_s: float = .1
    noise_m: float = .015           # LiDAR range noise, 1 sigma
    gain: float = .5                # PostLocalizer correction gain per good scan
    nav: str = 'stand_in'           # 'stand_in' = trader2d's TraderFollower; 'follower' = the real car's
                                    # goal_follower.Follower (controller:=simple) with event_node's goal re-send
    follower: dict = field(default_factory=dict)   # FollowerConfig overrides
    safety: str = 'off'             # base_node's LiDAR SafetyReflex (car.launch safety:=true, the default, grass table)
                                    # on the delayed command: 'off'; 'robots' = only the other robots are in the scan
                                    # (as if posts/blocks were not seen); 'all' = posts, blocks and robots (the real car)
    safety_creep: float = 0.        # base_node safety_creep_mps (0 = off; Event 4 launch 0.10)
    blocked: bool = False           # game_core blocked_for wired (2026-12-09): base_node safety_stop at 2 Hz + the
                                    # follower's no-progress abort, through the real GameCore; False = always 0 (old)


class FollowerNav:
    """goal_follower.Follower behind trader2d's nav interface, with event_node's action semantics: a goal that ends
    (SUCCEEDED / ABORTED) is re-sent by event_node at most once a second while the Trader still asks for it."""

    def __init__(self, run, obstacles, cfg):
        self.run = run
        self.f = Follower(FollowerConfig(**cfg), obstacles)
        self.goal = None
        self.sent = -math.inf
        self.path = []
        self.reverse_left = 0.
        self.ends = collections.Counter()
        pc = run.real.pass_planner
        self.dodge = CrabDodge(obstacles, POSTS, overrides=pc) if pc is not None and run.real.car_dodge else None
        if self.dodge is not None:
            self.dodge.pp.cfg.lock_rad = math.radians(CRAB_LOCK_DEG)
        self.pass_planner = (self.dodge.pp if self.dodge is not None else
                             PassPlanner(PassConfig(enabled=True, **pc)) if pc is not None else None)
        self.rng = random.Random(f'tracker/{run.cfg.seed}')   # own stream: off and pass arms keep the same LiDAR noise
        self._moving_for = {}
        self.pass_boxes = list(obstacles)
        self.passing_steps = 0
        self._hist = []
        self._noise = {}
        self._still = 0.

    def _rivals(self, pose, others):
        """Tracker-like rival estimates, not the truth (the car's tracker is a ~10 Hz LiDAR track): 0.2 s old, velocity
        noise sigma 0.15 m/s (AR(1), 0.5 s), 10 % of the frames dropped (the last estimate is held). trader2d has no tracker model."""
        t = self.run.t
        cur = {}
        for o in others:
            if math.hypot(o[0] - pose[0], o[1] - pose[1]) < 6.:
                cur[o[5].id] = (o[0], o[1], o[2], o[3], o[4], o[5].vx, o[5].vy)
        self._hist.append((t, cur))
        while len(self._hist) > 2 and self._hist[1][0] <= t - .2:
            self._hist.pop(0)
        if self.rng.random() >= .10 or not hasattr(self, '_held'):
            self._held = {}
            old = self._hist[0][1]
            for k, (x, y, yaw, l, w, vx, vy) in old.items():
                nx, ny = self._noise.get(k, (0., 0.))      # AR(1), tau 0.5 s: a tracker's velocity error is not white
                f = math.exp(-.04 / .5)
                nx = nx * f + self.rng.gauss(0, .15) * math.sqrt(1 - f * f)
                ny = ny * f + self.rng.gauss(0, .15) * math.sqrt(1 - f * f)
                self._noise[k] = (nx, ny)
                pn = self.run.real.tracker_pos_noise_m
                ex, ey = (self.rng.gauss(0, pn), self.rng.gauss(0, pn)) if pn > 0 else (0., 0.)
                self._held[k] = dict(rid=k, x=x + vx * .2 + ex, y=y + vy * .2 + ey, yaw=yaw, length=l, width=w,   # re-extrapolated to now
                                     vx=vx + nx, vy=vy + ny)
        return [r for k, r in self._held.items() if k in cur or any(k in h for _, h in self._hist)]

    def _tracks(self, pose):
        """The rival estimates as /perception/tracks dicts (moving_for as tracking.Tracker: time above 0.15 m/s)."""
        t, out = self.run.t, []
        dt = self.run.cfg.dt
        rv = self._rivals(pose, self.run.others)
        for r in rv:
            m = self._moving_for.get(r['rid'], 0.) + dt if math.hypot(r['vx'], r['vy']) > .15 else 0.
            self._moving_for[r['rid']] = m
            out.append(dict(r, id=f"r{r['rid']}", seen=t, known_post=False, grey_block=False, moving_for=m))
        # the blocks, as the car's LiDAR tracker reports them: still tracks (grey_block stays False on the car),
        # inside the scan's ~250 deg and 6 m, with the tracker's position noise
        pn = self.run.real.tracker_pos_noise_m
        for i, b in enumerate(self.run.blocks):
            dx, dy = b[0] - pose[0], b[1] - pose[1]
            if math.hypot(dx, dy) >= 6. or math.cos(math.atan2(dy, dx) - pose[2]) < math.cos(math.radians(125)):
                continue
            ex, ey = (self.rng.gauss(0, pn), self.rng.gauss(0, pn)) if pn > 0 else (0., 0.)
            out.append(dict(id=f'b{i}', x=b[0] + ex, y=b[1] + ey, yaw=b[2], length=b[3], width=b[4], vx=0., vy=0., seen=t,
                            known_post=False, grey_block=False, moving_for=0.))
        return out

    def _may_pass(self, pose):
        """Never in a docking lane or within no_go_staging_m of the next staging point (and the planner itself refuses
        within no_go_post_m of any post opening)."""
        st = self.run.next_staging()
        if st is not None and math.hypot(st[0] - pose[0], st[1] - pose[1]) < self.pass_planner.cfg.no_go_staging_m:
            return False
        return all(trader2d.lane_gap(pose[:2], p, 1.5) >= .75 for p in POSTS)

    def set_goal(self, goal):
        self.goal = goal
        if goal is None:
            self.f.clear()
        else:
            self.f.set_goal(goal)
            self.sent = self.run.t

    def command(self, pose, v, speed_limit, obstacles):
        if self.goal is None:
            return 0., 0.
        if getattr(self.run, 'reflex', None) is not None:
            self.f.note_blocked(self.run.t, self.run.reflex.clear_distance if self.run.safety_stop else None)
        out_v, k, state = self.f.command(pose, v, speed_limit, self.run.t)
        self.run.cmd_vy = 0.
        pp = self.pass_planner
        if self.dodge is not None and state == 'DRIVING' and self.goal is not None:
            t = self.run.t
            plan = None
            self.dodge.update_tracks(t, self._tracks(pose))          # the car's tracker runs all the time
            if self.dodge.pp.state != 'IDLE' or self.dodge.may_pass(pose):
                # match_t = the referee clock (trader2d run.t), the car's /simulation/game_status elapsed_s
                plan = self.dodge.command(t, t, pose, self.run.car.v, self.goal, out_v, speed_limit,
                                          bool(self.run.safety_stop), math.radians(CRAB_LOCK_DEG))
            else:
                self.dodge.command(t, t, pose, self.run.car.v, self.goal, out_v, speed_limit, bool(self.run.safety_stop))
            if plan is not None:
                out_v, k, self.run.cmd_vy = plan
                self.passing_steps += 1
        elif pp is not None and state == 'DRIVING' and self.goal is not None:
            t = self.run.t
            active = pp.state != 'IDLE'
            self._still = self._still + self.run.cfg.dt if (active and abs(self.run.car.v) < .05) else 0.
            if active and (self.run.safety_stop or self._still > 1.5):    # the reflex stopped us / no progress: latch
                pp.latch(t)
            elif self._may_pass(pose) or active:
                rivals = self._rivals(pose, self.run.others)
                plan = pp.step(t, pose, self.goal, out_v, rivals, self.pass_boxes,
                               [tuple(p['opening'][:2]) for p in POSTS] + [tuple(p['staging'][:2]) for p in POSTS])
                if plan is not None:
                    pv, pk, pvy, _mode = plan
                    out_v, k = min(pv, speed_limit or pv), pk
                    self.run.cmd_vy = pvy * out_v / pv if pv else 0.
                    self.passing_steps += 1
        if state == 'SUCCEEDED' or state.startswith('ABORTED'):
            if self.f.state != getattr(self, '_last', None):
                self.ends[state.split(':')[0]] += 1
            if self.run.t - self.sent >= 1.:
                self.f.set_goal(self.goal)
                self.sent = self.run.t
        self._last = self.f.state
        return out_v, k


def add_stops(conf, share, rng):
    """A scripted trader that sometimes stops: each driving keyframe segment, with probability share, is split half
    way with a 2-5 s stop (pose held), and every later keyframe shifts by that time."""
    out, shift = [], 0.
    frames = conf['keyframes']
    for a, b in zip(frames, frames[1:] + [None]):
        out.append([a[0] + shift] + list(a[1:]))
        if b is None:
            break
        moving = math.hypot(b[1] - a[1], b[2] - a[2]) > .3 and b[0] > a[0]
        if moving and rng.random() < share:
            f = rng.uniform(.3, .7)
            tm = a[0] + f * (b[0] - a[0]) + shift
            mid = [tm, a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3]]
            stop = rng.uniform(2., 5.)
            out += [mid, [tm + stop] + mid[1:]]
            shift += stop
    return dict(conf, keyframes=out)


class RealCarRun(TraderRun):
    def __init__(self, cfg: TraderConfig | None = None, real: RealCarConfig | None = None):
        self.real = real or RealCarConfig()
        if self.real.nav == 'follower':   # event_node with controller:=simple
            cfg = replace(cfg or TraderConfig(), trader_kwargs={'prestage_heading_rad': PRESTAGE_HEADING_SIMPLE_RAD,
                                                                **(cfg.trader_kwargs if cfg else {})})
        if self.real.trader:
            cfg = replace(cfg or TraderConfig(), trader_kwargs={**(cfg.trader_kwargs if cfg else {}), **self.real.trader})
        super().__init__(cfg)
        r = self.real
        self.rng2 = random.Random(f'realcar/{self.cfg.seed}')
        self.rng_drift = random.Random(f'drift/{self.cfg.seed}')   # own stream: crab drift draws do not shift the LiDAR noise
        if r.rival_stop_share > 0:
            self.traders = [add_stops(c, r.rival_stop_share, random.Random(f'stops/{self.cfg.seed}/{i}'))
                            for i, c in enumerate(self.traders)]
        # odometry starts at 0 where the car is; map <- odom = the start pose (game_car.launch.py's static TF)
        self.odom = (0., 0., 0.)
        self.loc = PostLocalizer(POSTS, start_correction=self.start, nose_offset=SIZE[0] / 2, gain=r.gain, **r.loc)
        self.next_scan = 0.
        self.pending = []           # (deliver_at, stamp, odom pose at stamp, angles, ranges)
        self.cmds = collections.deque([(0., 0.)] * r.cmd_delay_steps)
        self.k_act = 0.
        self.max_pose_err = 0.
        self.cmd_vy = self.vy_act = self.lat_step = self.crab_s = 0.
        self._crabbing, self._drift_rate, self._hold_ref = False, 0., 0.
        self.dock_pose_err = []     # |belief - truth| at each BEEP start
        self.fits = 0
        if r.nav == 'follower':
            boxes = field_obstacles(POSTS) + list(self.blocks)
            self.nav = FollowerNav(self, boxes, r.follower)
        self.game = GameCore(POSTS) if r.blocked else None
        self.safety_stop = False
        self.next_status = 0.
        self.reorders_blocked = 0
        # base_node LiDAR safety: scans in the car frame already (mount x, no roll/yaw)
        self.reflex = SafetyReflex({'x': trader2d.MOUNT['x_m'], 'y': 0., 'yaw': 0., 'roll': False}, 'grass',
                                   creep_mps=r.safety_creep) if r.safety != 'off' else None
        self.safety_scans = []      # (deliver_at, angles, ranges)
        self.next_safety_scan = 0.
        self.safety_clip_s = 0.     # time the reflex cut a moving command to a stop (< 0.05 m/s)
        self.safety_slow_s = 0.     # time the reflex lowered a moving command
        self.stall = None           # [start t, state] while the car stands still outside BEEP / STAGE_STOP
        self.stalls = []            # (start, length s, state at start)
        self.stop_s = collections.Counter()   # standing still, by Trader state

    # ------------------------------------------------------------ sensing
    def _odom_step(self):
        """Integrate the car's true motion over the last step into the (imperfect) odometry."""
        r, car, dt = self.real, self.car, self.cfg.dt
        ds = car.v * dt * r.odo_scale
        dyaw = car.w * dt * r.yaw_scale + math.radians(r.gyro_bias_dpm / 60.) * dt
        x, y, yaw = self.odom
        mid = yaw + dyaw / 2
        lat = self.lat_step * r.odo_scale     # odometry sees the sideways travel (base_node crab path, johnny/dev e213684)
        self.odom = (x + ds * math.cos(mid) - lat * math.sin(mid), y + ds * math.sin(mid) + lat * math.cos(mid), wrap(yaw + dyaw))

    def sense(self, pose):
        r = self.real
        if self.reflex is not None:
            if self.t + 1e-9 >= self.next_safety_scan:
                self.next_safety_scan = self.t + 1. / r.scan_hz
                robots = [o[:5] for o in self.others]
                boxes = robots if r.safety == 'robots' else self.obstacles + robots
                boxes = [b for b in boxes if math.hypot(b[0] - pose[0], b[1] - pose[1]) < 3.]
                ang, rng = simulate_scan(pose, boxes, self.rng2, lidar_x=trader2d.MOUNT['x_m'], noise_m=r.noise_m)
                self.safety_scans.append((self.t + r.scan_latency_s, ang, rng))
            while self.safety_scans and self.safety_scans[0][0] <= self.t + 1e-9:
                at, ang, rng = self.safety_scans.pop(0)
                inc = float(ang[1] - ang[0])
                self.reflex.update_scan(at, [float(v) for v in rng], float(ang[0]), inc, range_min=.05)
        if r.fit or r.localize:
            if self.t + 1e-9 >= self.next_scan:
                self.next_scan = self.t + 1. / r.scan_hz
                near = [b for b in self.obstacles + [o[:5] for o in self.others]
                        if math.hypot(b[0] - pose[0], b[1] - pose[1]) < self.loc.fit_range_m + 1.5]
                if any(math.hypot(p['opening'][0] - pose[0], p['opening'][1] - pose[1]) < self.loc.fit_range_m + .5 for p in POSTS):
                    ang, rng = simulate_scan(pose, near, self.rng2, lidar_x=trader2d.MOUNT['x_m'], noise_m=r.noise_m)
                    self.pending.append((self.t + r.scan_latency_s, self.t, self.odom if r.pose else self._truth_as_odom(pose), ang, rng))
            while self.pending and self.pending[0][0] <= self.t + 1e-9:
                _, stamp, odo, ang, rng = self.pending.pop(0)
                if not r.localize:
                    keep = self.loc.correction
                self.loc.update(stamp, odo, ang, rng)
                if not r.localize:
                    self.loc.correction = keep
        if not r.pose:
            belief = pose
        else:
            belief = self.nav_pose()
            err = math.hypot(belief[0] - pose[0], belief[1] - pose[1])
            self.max_pose_err = max(self.max_pose_err, err)
        if r.fit:
            tags = self.loc.tags(self.t, self.odom if r.pose else self._truth_as_odom(pose))
        else:
            tags = super().sense(belief)[1]
        return belief, tags

    def nav_pose(self):
        """The map pose the Trader and the follower use (TF map -> base_link on the car)."""
        if self.real.localize_nav:
            return self.loc.map_pose(self.odom)
        return compose(self.start, self.odom)

    def _truth_as_odom(self, pose):
        return compose(invert(self.loc.correction), pose)

    # ------------------------------------------------------------ the drive
    def actuate(self, target_v, k):
        r = self.real
        if r.plant:
            self.cmds.append((target_v, k))
            target_v, k = self.cmds.popleft()
            self.safety_stop = False
            if self.reflex is not None and target_v != 0:
                limit = self.reflex.speed_limit(self.t, target_v, math.atan2(self.cmd_vy, target_v) if self.cmd_vy else 0.)
                if abs(target_v) > limit:
                    self.safety_stop = target_v > 0 and limit < .05
                    if abs(target_v) >= .05:
                        self.safety_slow_s += self.cfg.dt
                        if limit < .05:
                            self.safety_clip_s += self.cfg.dt
                    target_v = math.copysign(limit, target_v)
            if abs(target_v) < .05:
                target_v = 0.
            elif abs(target_v) < r.stall_speed:
                target_v = 0.
            elif abs(target_v) < r.min_speed:
                target_v = math.copysign(r.min_speed, target_v)
            self.k_act += (k - self.k_act) * min(1., self.cfg.dt / r.steer_lag_s)
            k = self.k_act
            self.vy_act += (self.cmd_vy - self.vy_act) * min(1., self.cfg.dt / r.steer_lag_s)
        self.car.step(target_v, k, self.cfg.dt)
        # crab: the car travels vy off its heading (|vy| <= v tan(lock)), heading unchanged by it
        vy = max(-abs(self.car.v) * LOCK_TAN, min(abs(self.car.v) * LOCK_TAN, self.vy_act)) * r.crab_gain if r.plant else 0.
        self.lat_step = vy * self.cfg.dt
        on = abs(self.lat_step) > .03 * self.cfg.dt          # a real sidestep, not the residue of the steering lag
        if self.lat_step:
            x, y, th = self.car.pose
            if on and r.crab_hold:
                if not self._crabbing:
                    self._hold_ref = th
                kp, cap = r.crab_hold
                th += max(-cap, min(cap, kp * wrap(self._hold_ref - th))) * self.cfg.dt
            if on and r.crab_drift_deg_per_4m:
                if not self._crabbing:
                    lo, hi = r.crab_drift_deg_per_4m
                    self._drift_rate = math.radians(self.rng_drift.uniform(lo, hi) * self.rng_drift.choice((-1, 1)) / 4.)
                th += self._drift_rate * abs(self.car.v) * self.cfg.dt
            self.car.pose = (x - self.lat_step * math.sin(th), y + self.lat_step * math.cos(th), th)
        if on:
            self.crab_s += self.cfg.dt
        self._crabbing = on
        self._odom_step()

    def blocked_for(self):
        if self.game is None:
            return 0.
        if self.t + 1e-9 >= self.next_status:          # drive/status at 2 Hz
            self.next_status = self.t + .5
            self.game.set_drive_status(self.t, dict(safety_stop=self.safety_stop))
        ends = getattr(self.nav, 'ends', None)
        if ends is not None and self.nav.f.state.startswith('ABORTED') and 'progress' in self.nav.f.state:
            self.game.set_follower_status(self.t, dict(state=self.nav.f.state))
        b = self.game.blocked_for(self.t)
        if b > 5:
            self._blocked_now = True
        return b

    def step(self):
        before = self.state
        self.cmd_vy = 0.
        ok = super().step()
        if (self.state or '').startswith('REORDER') and getattr(self, '_blocked_now', False):
            self.reorders_blocked += 1
        self._blocked_now = False
        st = (self.state or '').split('/')[0]
        if abs(self.car.v) < .03 and st not in ('BEEP', 'DONE'):
            self.stop_s[st] += self.cfg.dt
            if self.stall is None:
                self.stall = [self.t, st]
        elif self.stall is not None:
            self.stalls.append((round(self.stall[0], 2), round(self.t - self.stall[0], 2), self.stall[1]))
            self.stall = None
        if self.state != before and self.state and self.state.startswith('BEEP'):
            b = self.nav_pose() if self.real.pose else self.car.pose
            self.dock_pose_err.append(round(math.hypot(b[0] - self.car.pose[0], b[1] - self.car.pose[1]), 3))
        return ok

    def summary(self):
        s = super().summary()
        s.update(max_pose_err_m=round(self.max_pose_err, 3), dock_pose_err_m=self.dock_pose_err,
                 rejected_fits=self.loc.rejected, fix_skipped=dict(self.loc.skipped), nav_ends=dict(getattr(self.nav, 'ends', {})))
        if self.stall is not None:
            self.stalls.append((round(self.stall[0], 2), round(self.t - self.stall[0], 2), self.stall[1]))
        worst = max(self.stalls, key=lambda x: x[1], default=(None, 0., None))
        s.update(stopped_s=round(sum(self.stop_s.values()), 1),
                 stopped_by_state={k: round(v, 1) for k, v in self.stop_s.most_common()},
                 longest_stall=worst, safety_stop_s=round(self.safety_clip_s, 1),
                 safety_slow_s=round(self.safety_slow_s, 1), blocked_reorders=self.reorders_blocked,
                 reorders=sum(1 for _, st, _ in self.transitions if st == 'REORDER'),
                 detours=getattr(getattr(self.nav, 'f', None), 'detours', 0),
                 passing_steps=getattr(self.nav, 'passing_steps', 0), crab_s=round(self.crab_s, 1),
                 pass_modes=dict(self.nav.pass_planner.mode_steps) if getattr(self.nav, 'pass_planner', None) else {},
                 passes=getattr(getattr(self.nav, 'pass_planner', None), 'passes', 0),
                 pass_aborts=getattr(getattr(self.nav, 'pass_planner', None), 'aborts', 0),
                 pass_max_offset=round(getattr(getattr(self.nav, 'pass_planner', None), 'max_offset', 0.), 2))
        return s


MODES = {
    'oracle': None,                                                    # trader2d as is
    'plant': RealCarConfig(pose=False, fit=False, localize=False),
    'drift': RealCarConfig(fit=False, localize=False),                 # oracle tags on a drifting pose, no fix
    'all': RealCarConfig(),
    'all_stall20': RealCarConfig(stall_speed=.25, min_speed=.30),      # if 15 % stalls and 20 % (~0.29 m/s) is needed
    'all_drift4': RealCarConfig(gyro_bias_dpm=4., odo_scale=1.05),
    'car': RealCarConfig(nav='follower'),                              # Friday: everything + controller:=simple
    'car_stall20': RealCarConfig(nav='follower', stall_speed=.25, min_speed=.30),  # car if 15 % stalls (TRADER_MIN_REQUEST)
    'car_drift4': RealCarConfig(nav='follower', gyro_bias_dpm=4., odo_scale=1.05),  # car with all_drift4's odometry error
    'car_safe': RealCarConfig(nav='follower', safety='robots'),     # car + base_node LiDAR stop for robots only
    'car_safe_all': RealCarConfig(nav='follower', safety='all'),    # car + LiDAR stop on everything (posts too)
    'car_creep': RealCarConfig(nav='follower', safety='all', safety_creep=.10),   # + base_node safety_creep_mps 0.10
    'car_creep_blk': RealCarConfig(nav='follower', safety='all', safety_creep=.10, blocked=True),  # + blocked_for wired
    'car_detour': RealCarConfig(nav='follower', safety='all', safety_creep=.10, blocked=True,
                                follower={'blocked_detour_s': 2.0}),   # + follower blocked_detour_s 2 (not landed)
    # post_localize:=false (game_car.launch default until 2026-12-09): tags from the fit, navigation on odometry
    'car_creep_nav_odom': RealCarConfig(nav='follower', safety='all', safety_creep=.10, blocked=True, localize_nav=False),
}
# PostLocalizer map-correction guards (2026-12-09 jump fix candidates), on top of car_creep_blk. Since 2026-12-09 the
# Trader leaves DOCK_WAIT_PERCEPTION after PERCEPTION_WAIT_S; _nopw = without that (wait forever, as before)
NOPW = dict(perception_wait_s=None)
MODES['car_creep_blk_nopw'] = replace(MODES['car_creep_blk'], trader=NOPW)
MODES['car_creep_nav_odom_nopw'] = replace(MODES['car_creep_nav_odom'], trader=NOPW)
for _name, _loc in (('inl30', dict(fix_min_inliers=30)), ('turn02', dict(fix_max_turn_rad_s=.2)),
                    ('gate', dict(fix_gate_m=.3, fix_gate_rad=math.radians(3))),
                    ('inl30_turn02', dict(fix_min_inliers=30, fix_max_turn_rad_s=.2))):
    MODES['car_creep_' + _name] = replace(MODES['car_creep_blk'], loc=_loc)
    MODES['car_creep_' + _name + '_nopw'] = replace(MODES['car_creep_blk'], loc=_loc, trader=NOPW)
MODES['car_creep_nav_odom_turn02'] = replace(MODES['car_creep_nav_odom'], loc=dict(fix_max_turn_rad_s=.2))
# Friday Event 4 stack as launched (2026-12-09): car_creep_blk + the game_car.launch turn guard default 0.2 rad/s.
# _detour / _backup = the follower's blocked recoveries (both default off on the car) on top of it.
MODES['fri'] = MODES['car_creep_turn02']
for _n, _modes in (('all', ('opp', 'crab', 'front')), ('opp', ('opp',)), ('front', ('front',)), ('crab', ('crab',))):
    MODES['fri_pass_' + _n] = replace(MODES['fri'], pass_planner=dict(modes=_modes))
MODES['fri_pass_all_drift'] = replace(MODES['fri_pass_all'], crab_drift_deg_per_4m=(5., 20.))
_V5 = dict(modes=('crab',), strict_trigger=True, min_start_t=20., hold_in_base=True, no_go_post_m=3.5, open_ground_m=.35, end_clear_m=.25)
MODES['fri_pass_v5'] = replace(MODES['fri'], crab_hold=(2., .6), pass_planner=dict(_V5))
MODES['fri_pass_v5_drift'] = replace(MODES['fri_pass_v5'], crab_drift_deg_per_4m=(5., 20.))
MODES['fri_pass_v5_drift_nohold'] = replace(MODES['fri_pass_v5_drift'], crab_hold=None)
# Friday crab gate (O9, 2026-12-10): the car's glue after the T2 review fixes, referee clock, hold + J40 drift
MODES['fri_crab'] = replace(MODES['fri'], crab_hold=(2., .6), crab_drift_deg_per_4m=(5., 20.), pass_planner=dict(FRIDAY_V5),
                            car_dodge=True)
# T2 re-review realism: tracker position noise 2.5 cm and 30 % of the rivals' driving segments with a stop half way
REALISM = dict(tracker_pos_noise_m=.025, rival_stop_share=.3)
MODES['fri_real'] = replace(MODES['fri'], **REALISM)
MODES['fri_crab_real'] = replace(MODES['fri_crab'], **REALISM)
MODES['fri_pass_fixed'] = replace(MODES['fri'], pass_planner=dict(fixed_offset_m=.8))
MODES['fri_detour'] = replace(MODES['fri'], follower={'blocked_detour_s': 2.0})
MODES['fri_backup'] = replace(MODES['fri'], follower={'blocked_backup_s': 3.0})


def run_one(args):
    seed, mode, blocks, traffic, told, blind = (*args, *(None, None, None, False, None, False)[len(args):])[:6]
    traffic = bool(traffic)
    cfg = TraderConfig(seed=seed, blocks=blocks, traffic=traffic, told_blocks=told, tell_trader_blocks=not blind)
    run = TraderRun(cfg) if MODES[mode] is None else RealCarRun(cfg, MODES[mode])
    s = run.run()
    s['mode'] = mode
    s['log'] = run.log
    return s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seeds', type=int, default=0)
    ap.add_argument('--first-seed', type=int, default=0)
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--blocks', default='proposal', help="PHYSICAL blocks: a layout, 'none', or layout@in2 / layout@rot45")
    ap.add_argument('--told', default=None, help='layout the Trader is told (default: the physical --blocks)')
    ap.add_argument('--blind', action='store_true', help='do not tell the Trader where the blocks are')
    ap.add_argument('--modes', default='oracle,plant,drift,all')
    ap.add_argument('--traffic', action='store_true', help='two scripted dumb traders (trader2d --traffic)')
    ap.add_argument('--workers', type=int, default=0, help='pool size (default: all cores but one)')
    ap.add_argument('-v', action='store_true')
    a = ap.parse_args(argv)
    modes = a.modes.split(',')
    seeds = [a.seed] if a.seed is not None else list(range(a.first_seed, a.first_seed + max(a.seeds, 1)))
    jobs = [(s, m, a.blocks, a.traffic, a.told, a.blind) for m in modes for s in seeds]
    if len(jobs) <= 2:
        rows = [run_one(j) for j in jobs]
    else:
        with mp.Pool(a.workers or max(1, (os.cpu_count() or 2) - 1)) as pool:   # leave one core free
            rows = pool.map(run_one, jobs, chunksize=1)
    for m in modes:
        rs = [r for r in rows if r['mode'] == m]
        n = len(rs)
        print(f"{m:11s} passed {sum(r['passed'] for r in rs)}/{n}  4 trades {sum(r['trades'] == 4 for r in rs)}/{n}  "
              f"exited {sum(r['exited'] for r in rs)}/{n}  restarts {sum(r['restarts'] for r in rs)}  "
              f"invalid beeps {sum(len(r['invalid_beeps']) for r in rs)}  own contacts {sum(r['contact_steps'] > 0 for r in rs)}  "
              f"median time {sorted(r['time_s'] for r in rs)[n // 2]:.0f} s"
              + (f"  max pose err {max(r.get('max_pose_err_m', 0) for r in rs):.2f} m" if m != 'oracle' else ''))
        if a.traffic or any('stopped_s' in r for r in rs):
            print(f"            traffic: struck {sum(r['struck_steps'] > 0 for r in rs)} runs  routed contacts "
                  f"{sum(r['routed_contact_steps'] > 0 for r in rs)} runs  in 180 s {sum(r['exited'] and r['time_s'] <= 180 for r in rs)}/{n}")
            for r in rs:
                if 'stopped_s' in r:
                    print(f"            seed {r['seed']:3d} {(r['result'] or '')[:22]:22s} {r['time_s']:6.1f} s trades {r['trades']} "
                          f"restarts {r['restarts']} own {r['contact_steps']} routed {r['routed_contact_steps']} struck {r['struck_steps']} "
                          f"stopped {r['stopped_s']} s (safety {r['safety_stop_s']} s) longest {r['longest_stall']} "
                          f"aborts {r['nav_ends'].get('ABORTED', 0)} reorders {r.get('reorders', 0)} "
                          f"(blocked {r.get('blocked_reorders', 0)}) {sorted(r['contacts'])}")
        results = collections.Counter(r['result'].split(';')[0] if r['result'] else None for r in rs)
        print('            results', dict(results))
        if a.v:
            for r in rs:
                print('\n'.join(r['log']))
                print({k: v for k, v in r.items() if k != 'log'})
    return rows


if __name__ == '__main__':
    main()
