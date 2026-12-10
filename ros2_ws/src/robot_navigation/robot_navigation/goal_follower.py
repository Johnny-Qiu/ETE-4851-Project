"""Simple goal follower for the real car: a NavigateToPose action server that stands in for Nav2's controller.

Why (2026-12-08, Friday competition): Nav2 + MPPI never drove the real car (J9), and the Hunter/Evader were tuned
in simulation/match2d against its GoalFollower (shortest collision-free Dubins path + pure pursuit), not MPPI. This
is that follower, ported, with the real-car lessons from J10 (EKF square on grass):
  - pure-pursuit lookahead grows with speed (lookahead_gain * |v|): the IMU -> wheels loop delay is ~0.4-0.6 s,
    and short lookaheads weave (Event 2 lane retune, SHARED_NOTES 2026-12-08);
  - StallBoost: grass + 4WS scrub stalls the car at low command in corners; raise the command while the EKF says
    the car is not moving;
  - planning radius larger than the 0.40 m lock radius: full lock on grass scrubs and stalls (circle_slip).

Same contract as Nav2 for event_node: action `navigate_to_pose`, commands on `cmd_vel` (remapped to /nav2/cmd_vel
under game_control), absolute /speed_limit. A new goal preempts the active one (aborted), like Nav2.
Obstacles for planning: the four U posts (posts_file) and the announced cinder blocks (block_layout). Anything
else (robots, unknown boxes) is left to the base node's LiDAR safety reflex, which slows and stops the car.

  - curve speed cap (J31 prep, 2026-12-08): v <= sqrt(max_lat_accel / |curvature|) on the commanded curvature and on
    the planned path ahead (braking at decel), so 1.5 m/s does not take a 0.7 m plan arc at 3.2 m/s^2.

Pure logic (no ROS) is at the top so tests run anywhere: dubins_paths, sample_path, curve_speed_cap, Follower,
StallBoost.
"""
import math

REAR_LIDAR_FREE_M = 0.8   # reverse only this far at a time: the LiDAR sees forward only


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def point_in_box(p, box, inflate=0.):
    """box = (cx, cy, yaw, length along yaw, width)."""
    cx, cy, yaw, length, width = box
    dx, dy = p[0] - cx, p[1] - cy
    c, s = math.cos(yaw), math.sin(yaw)
    return abs(c * dx + s * dy) <= length / 2 + inflate and abs(-s * dx + c * dy) <= width / 2 + inflate


def dubins_paths(start, goal, R):
    """All valid Dubins words from start=(x,y,yaw) to goal=(x,y,yaw): yields (length, [(seg_type, seg_len)])."""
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


def curve_speed_cap(path, i, k_cmd, a_lat, decel, horizon_m):
    """Highest speed that keeps lateral acceleration <= a_lat (m/s^2): on the commanded curvature now, and on every
    curved stretch of path[i:] within horizon_m, where the car may still be faster by what it can brake (decel) before
    getting there: v <= sqrt(a_lat / kappa + 2 * decel * s). path = [(x, y, yaw), ...]. a_lat <= 0: no cap (inf)."""
    if not a_lat or a_lat <= 0:
        return math.inf
    cap = math.sqrt(a_lat / abs(k_cmd)) if abs(k_cmd) > 1e-6 else math.inf
    s = 0.
    for j in range(i, len(path) - 1):
        p, q = path[j], path[j + 1]
        ds = math.hypot(q[0] - p[0], q[1] - p[1])
        if ds < 1e-9:
            continue
        kappa = abs(wrap(q[2] - p[2])) / ds
        if kappa > 1e-6:
            cap = min(cap, math.sqrt(a_lat / kappa + 2 * decel * s))
        s += ds
        if s >= horizon_m:
            break
    return cap


class FollowerConfig:
    def __init__(self, **kw):
        self.max_speed = 1.0        # m/s; event_node's /speed_limit can only lower it
        self.min_speed = 0.35       # m/s while moving (lower stalls on grass; J10 corners)
        self.reverse_speed = 0.35
        self.plan_radius = 0.7      # m; planning turn radius (> 0.40 m lock: full lock scrubs on grass)
        self.min_radius = 0.45      # m; tightest curvature the pursuit may command
        self.lookahead_min = 0.7    # m
        self.lookahead_gain = 1.4   # s; lookahead = max(min, gain * |v|) (loop delay ~0.4-0.6 s)
        self.decel = 0.6            # m/s^2 for the stop-at-goal speed profile
        self.xy_tol = 0.25          # m; goal reached (EKF error ~0.1 m on grass)
        self.yaw_tol = 0.6          # rad; else one short reverse and re-approach (max yaw_retries)
        self.yaw_retries = 1
        self.reverse_axis_m = 2.0   # m; yaw-goal back-ups steer toward the goal axis this far behind the goal, 0 = straight
        self.off_path = 0.5         # m; replan when this far off the path
        self.clearance = 0.35       # m; obstacle inflation for planning
        self.goal_free_m = 0.6      # m; ignore obstacle hits this close to the goal (hides park next to cover)
        self.progress_m = 0.3       # abort if not this much closer within progress_s
        self.progress_s = 10.0
        self.pass_tol = 0.5         # m; driven past the goal (along its heading) this close counts as reached
        self.k_integral = 0.3       # 1/(m^2 s); curvature integral on cross-track error (the car pulls left)
        self.integral_max = 0.3     # 1/m (~2 deg of axle angle)
        self.blocked_detour_s = 0.0  # s; base_node's LiDAR safety has held us stopped this long while DRIVING -> mark
                                     # what it sees ahead as a temporary obstacle, back up, re-plan round it. 0 = off
                                     # (2026-12-09 trader2d: 0.9 m odometry drift drove the planned line into a block)
        self.max_lat_accel = 2.0    # m/s^2; curve speed cap v <= sqrt(a / |curvature|), 0 = off (grass held 2.1 without
                                    # sliding, SHARED_NOTES 2026-12-08 22:00; 1.5 m/s on the 0.7 m plan arc = 3.2)
        # Blocked recovery (laptop 2026-12-09, trader2d car_creep_blk seed 65): the plan grazed a block the pose error
        # hid, base_node's LiDAR reflex held the car 0.25 m short for 390 s; aborts, re-sends and Trader reorders all
        # restarted the same forward plan. Still this long while DRIVING (and, on the car, base_node says Safety) ->
        # back up straight, mark a planning box where we were blocked, replan around it. 0 = off.
        self.blocked_backup_s = 0.0      # WIP default off (laptop 06:35); 3.0 under test
        self.blocked_backup_m = 0.5
        self.blocked_still_mps = 0.03
        self.blocked_box_ahead_m = 0.40   # base_link -> centre of the marked box (bumper 0.17 + reflex margin 0.10 + half)
        self.blocked_box_len_m = 0.25      # marked box length along our heading (floats: every setting is a ROS param)
        self.blocked_box_wid_m = 0.30
        self.blocked_box_s = 30.0          # the marked box is forgotten after this (robots move)
        for k, v in kw.items():
            if not hasattr(self, k):
                raise TypeError('unknown follower setting ' + k)
            setattr(self, k, v)


class Follower:
    """Pure logic. set_goal(goal), then command(pose, v_meas, speed_limit, t) -> (v, curvature, state) every tick.
    state: 'DRIVING', 'REVERSING', 'SUCCEEDED', 'ABORTED: <why>', 'IDLE'."""

    def __init__(self, cfg=None, obstacles=()):
        self.cfg = cfg or FollowerConfig()
        self.obstacles = list(obstacles)
        self.goal = None
        self.path = []
        self.i = 0
        self.state = 'IDLE'
        self.reverse_left = 0.
        self.retries = 0
        self.best_d = math.inf
        self.best_t = None
        self.bias = 0.          # learned curvature bias (steering pull); kept across goals
        self.last_t = None
        self.done_goal = None   # last goal we reported SUCCEEDED
        self.tight = False      # same goal re-sent after a success: the caller wants it closer (Nav2 checker 0.1 m)
        self.curve_look = 0.    # lookahead held while the curve cap slows us (else it shrinks with v and weaves)
        self.base_obstacles = list(self.obstacles)
        self.marked = []        # (box, expires_t) from blocked recoveries
        self.still_since = None # kept across set_goal: re-sends and reorders must not restart the blocked timer
        self.unblocking = False
        self.blocked_count = 0
        self.temp_obstacles = []  # (expires_t, box) from blocked_detour_s
        self.blocked_since = None
        self.blocked_clear = None
        self.detour_reverse = False
        self.detours = 0

    def set_goal(self, goal):
        """goal = (x, y, yaw or None). Always restarts (the action server decides when a goal is new)."""
        self.goal = (goal[0], goal[1], goal[2] if len(goal) > 2 else None)
        g0 = self.done_goal
        # 2026-12-08 CoppeliaSim: the Evader re-sent a goal we called reached (0.19 m, 20 deg off) every second and
        # the car never moved again. A re-sent reached goal = back up and re-approach with tight tolerances.
        # Only after a SUCCESS (laptop 2026-12-09, trader2d car_drift4): after a no-progress ABORT 1.8 m from the goal the
        # re-send backed up another 0.8 m far from it (Trader route reverse 2.0-2.2 m > 1.6 m budget).
        self.tight = bool(g0 and self.state == 'SUCCEEDED' and math.hypot(g0[0] - self.goal[0], g0[1] - self.goal[1]) < 0.05)
        self.path, self.i, self.state = [], 0, 'DRIVING'
        self.reverse_left, self.retries, self.unblocking = 0., 0, False
        if self.tight:
            self.state, self.reverse_left = 'REVERSING', REAR_LIDAR_FREE_M
        self.best_d, self.best_t = math.inf, None

    def clear(self):
        self.goal, self.path, self.state = None, [], 'IDLE'

    def _set_obstacles(self):
        self.obstacles = self.base_obstacles + [b for b, _ in self.marked] + [b for _, b in self.temp_obstacles]

    def note_blocked(self, t, clear_m):
        """Each tick from base_node's drive/status: clear_m = clear_ahead while safety_stop is set, else None."""
        if clear_m is None:
            self.blocked_since = None
        elif self.blocked_since is None:
            self.blocked_since = t
        self.blocked_clear = clear_m

    def _detour(self, pose, t):
        """Whatever stopped us (LiDAR, straight ahead) becomes a 0.4 m box for 20 s; back up on full lock so the nose
        swings toward the goal (up to REAR_LIDAR_FREE_M), then re-plan."""
        x, y, yaw = pose
        ahead = 0.17 + max(0., self.blocked_clear or 0.) + 0.2
        box = (x + ahead * math.cos(yaw), y + ahead * math.sin(yaw), yaw, 0.4, 0.4)
        self.temp_obstacles = [(e, b) for e, b in self.temp_obstacles if e > t] + [(t + 20., box)]
        self._set_obstacles()
        self.state, self.reverse_left, self.path = 'REVERSING', REAR_LIDAR_FREE_M, []
        self.detour_reverse, self.blocked_since = True, None
        self.best_d, self.best_t = math.inf, None        # the detour is progress: restart the watchdog
        self.detours += 1

    def _collides(self, pts):
        g = self.goal
        return any(point_in_box(p, box, self.cfg.clearance) for p in pts[::2]
                   if math.hypot(p[0] - g[0], p[1] - g[1]) > self.cfg.goal_free_m for box in self.obstacles)

    def plan(self, pose):
        R = self.cfg.plan_radius
        gx, gy, gyaw = self.goal
        if gyaw is None:
            gyaw = math.atan2(gy - pose[1], gx - pose[0])
        goal = (gx, gy, gyaw)
        words = sorted(dubins_paths(pose, goal, R), key=lambda z: z[0])
        if not words:   # numerically degenerate (on the goal already): head straight at it
            self.path, self.i = [pose, (gx, gy, gyaw)], 0
            return
        for _, segs in words:
            pts = sample_path(pose, segs, R)
            if not self._collides(pts[3:]):
                self.path, self.i = pts, 0
                return
        direct = sample_path(pose, words[0][1], R)
        h = math.atan2(gy - pose[1], gx - pose[0])

        def leg(a, b):
            ws = list(dubins_paths(a, b, R))
            if not ws:
                return math.inf, [a, b]
            length, segs = min(ws, key=lambda z: z[0])
            return length, sample_path(a, segs, R)

        cands = []
        for box in self.obstacles:
            if not self._collides_box(direct, box):
                continue
            off = max(box[3], box[4]) / 2 + self.cfg.clearance + 0.6
            for s in (1, -1):
                via = (box[0] - s * off * math.sin(h), box[1] + s * off * math.cos(h), h)
                (la, pa), (lb, pb) = leg(pose, via), leg(via, goal)
                pts = pa + pb[1:]
                cands.append((self._collides(pts[3:]), la + lb, pts))
        self.path = min(cands, key=lambda z: (z[0], z[1]))[2] if cands else direct
        self.i = 0

    def _collides_box(self, pts, box):
        g = self.goal
        return any(point_in_box(p, box, self.cfg.clearance) for p in pts[3::2]
                   if math.hypot(p[0] - g[0], p[1] - g[1]) > self.cfg.goal_free_m)

    def _blocked_check(self, pose, v_meas, t, blocked):
        """True when the blocked recovery starts now (see FollowerConfig.blocked_backup_s)."""
        cfg = self.cfg
        stuck = (True if blocked is None else bool(blocked)) and abs(v_meas) < cfg.blocked_still_mps
        if cfg.blocked_backup_s <= 0 or not stuck:
            self.still_since = None
            return False
        if self.still_since is None:
            self.still_since = t
        if t - self.still_since < cfg.blocked_backup_s:
            return False
        x, y, yaw = pose
        a = cfg.blocked_box_ahead_m
        self.marked = (self.marked + [((x + a * math.cos(yaw), y + a * math.sin(yaw), yaw, cfg.blocked_box_len_m, cfg.blocked_box_wid_m),
                                       t + cfg.blocked_box_s)])[-3:]
        self._set_obstacles()
        self.still_since, self.unblocking, self.blocked_count = None, True, self.blocked_count + 1
        self.state, self.reverse_left, self.path = 'REVERSING', cfg.blocked_backup_m, []
        self.best_t = t     # the back-up is not "no progress"
        return True

    def command(self, pose, v_meas, speed_limit, t, blocked=None):
        """blocked: base_node reports a Safety stop (None = unknown: any stand-still while DRIVING counts)."""
        cfg = self.cfg
        if self.marked and any(e <= t for _, e in self.marked):
            self.marked = [(b, e) for b, e in self.marked if e > t]
            self._set_obstacles()
            if self.state == 'DRIVING':
                self.path = []
        if self.goal is None or self.state in ('IDLE', 'SUCCEEDED') or self.state.startswith('ABORTED'):
            if not self.state.startswith('ABORTED'):
                self.still_since = None
            return 0., 0., self.state
        x, y, yaw = pose
        gx, gy, gyaw = self.goal
        d = math.hypot(gx - x, gy - y)
        if self.state == 'DRIVING' and self._blocked_check(pose, v_meas, t, blocked):
            return -cfg.reverse_speed, 0., self.state
        if self.temp_obstacles and min(e for e, _ in self.temp_obstacles) <= t:
            self.temp_obstacles = [(e, b) for e, b in self.temp_obstacles if e > t]
            self._set_obstacles()
        if (cfg.blocked_detour_s > 0 and self.state == 'DRIVING' and self.blocked_since is not None
                and t - self.blocked_since >= cfg.blocked_detour_s):
            self._detour(pose, t)
        # progress watchdog (stuck behind a robot the LiDAR safety stopped us for, or stalled in a corner)
        if d < self.best_d - cfg.progress_m or self.best_t is None:
            self.best_d, self.best_t = min(self.best_d, d), t
        elif t - self.best_t > cfg.progress_s:
            self.state = 'ABORTED: no progress for %.0f s' % cfg.progress_s
            return 0., 0., self.state
        if self.state == 'REVERSING':
            # re-sent goal we are already sitting on within the tight tolerances: done, do not back up (C2 planner_1208d:
            # the Evader re-sent its reached hide every ~4 s, the car never stood still, HIDE slipped past 50 s)
            if self.tight and self.reverse_left == REAR_LIDAR_FREE_M and d < 0.12 and (
                    gyaw is None or abs(wrap(gyaw - yaw)) < 0.15):
                self.state, self.done_goal = 'SUCCEEDED', self.goal
                return 0., 0., self.state
            self.reverse_left -= abs(v_meas) * 0.05
            if self.detour_reverse:
                err = wrap(math.atan2(gy - y, gx - x) - yaw)
                if self.reverse_left <= 0 or (abs(err) < 0.4 and self.reverse_left < REAR_LIDAR_FREE_M - 0.3):
                    self.state, self.path, self.detour_reverse, self.reverse_left = 'DRIVING', [], False, 0.
                    return 0., 0., 'DRIVING'
                kmax = 1 / cfg.min_radius
                return -cfg.reverse_speed, (-math.copysign(kmax, err) if abs(err) > 0.2 else 0.), 'REVERSING'
            straight = self.unblocking
            if self.reverse_left <= 0:
                self.state, self.path, self.unblocking = 'DRIVING', [], False
                self.detour_reverse = False
            k = 0.
            if gyaw is not None and cfg.reverse_axis_m > 0 and not straight:
                # back up toward the goal axis (a point reverse_axis_m behind the goal), not straight along a wrong
                # heading: the re-approach is then ~straight instead of a Dubins loop (laptop 2026-12-09, trader2d
                # car_drift4: straight back-ups left 0.25-0.35 m / 0.3-0.5 rad, the loop hit the 10 s no-progress abort)
                px, py = gx - cfg.reverse_axis_m * math.cos(gyaw), gy - cfg.reverse_axis_m * math.sin(gyaw)
                err = wrap(math.atan2(py - y, px - x) - (yaw + math.pi))
                look = max(1.0, math.hypot(px - x, py - y))
                kmax = 1 / cfg.min_radius
                k = max(-kmax, min(kmax, -2 * math.sin(err) / look))   # moving backward: dyaw = -k ds
            return -cfg.reverse_speed, k, 'REVERSING'
        heading = gyaw if gyaw is not None else (self.path[-1][2] if self.path else None)
        passed = heading is not None and (x - gx) * math.cos(heading) + (y - gy) * math.sin(heading) > 0
        xy_tol, yaw_tol, retries = (0.12, 0.15, 3) if self.tight else (cfg.xy_tol, cfg.yaw_tol, cfg.yaw_retries)
        if d < xy_tol or (not self.tight and passed and d < cfg.pass_tol and self.path and self.i > len(self.path) * 0.5):
            if gyaw is not None and abs(wrap(gyaw - yaw)) > yaw_tol and self.retries < retries:
                self.retries += 1
                self.state, self.reverse_left = 'REVERSING', REAR_LIDAR_FREE_M
                return -cfg.reverse_speed, 0., self.state
            self.state, self.done_goal = 'SUCCEEDED', self.goal
            return 0., 0., self.state
        if not self.path:
            self.plan(pose)
        window = self.path[self.i:self.i + 30]
        j = min(range(len(window)), key=lambda n: math.hypot(window[n][0] - x, window[n][1] - y))
        self.i += j
        near = self.path[self.i]
        if math.hypot(near[0] - x, near[1] - y) > cfg.off_path:
            self.plan(pose)
            near = self.path[0]
        # cross-track error (left of the path +) -> curvature integral, only while tracking at speed
        cross = -(x - near[0]) * math.sin(near[2]) + (y - near[1]) * math.cos(near[2])
        dt = 0. if self.last_t is None else min(0.2, t - self.last_t)
        self.last_t = t
        if abs(v_meas) > 0.2 and abs(cross) < cfg.off_path:
            self.bias = max(-cfg.integral_max, min(cfg.integral_max, self.bias - cfg.k_integral * cross * dt))
        remaining = max(d, (len(self.path) - 1 - self.i) * 0.1)
        look = max(cfg.lookahead_min, cfg.lookahead_gain * abs(v_meas), self.curve_look)
        n_ahead = max(1, int(look / 0.1))
        k_end = min(len(self.path) - 1, self.i + n_ahead)
        tx, ty, _ = self.path[k_end]
        if self.i + n_ahead >= len(self.path) - 1:   # carrot past the goal along its final heading
            ext = max(0., look - math.hypot(tx - x, ty - y))
            tx, ty = tx + ext * math.cos(self.path[-1][2]), ty + ext * math.sin(self.path[-1][2])
        err = wrap(math.atan2(ty - y, tx - x) - yaw)
        kmax = 1 / cfg.min_radius
        k = max(-kmax, min(kmax, 2 * math.sin(err) / look + self.bias))
        vmax = min(cfg.max_speed, speed_limit if speed_limit and speed_limit > 0 else cfg.max_speed)
        stop_speed = math.sqrt(2 * cfg.decel * max(0., remaining - cfg.xy_tol * 0.5))
        curve = curve_speed_cap(self.path, self.i, k, cfg.max_lat_accel, cfg.decel, vmax * vmax / (2 * cfg.decel))
        free = min(vmax, stop_speed)
        # slowed only by the curve cap: keep the lookahead of the free speed, so the car drives the same line slower
        self.curve_look = cfg.lookahead_gain * free if curve < free else 0.
        v = min(free, curve, vmax * max(0.3, math.cos(min(abs(err), 1.2))))
        v = max(min(cfg.min_speed, vmax), v)
        return v, k, 'DRIVING'


class StallBoost:
    """From johnny/diagnostics/square_drive.py (J10 grass): adds speed while commanded to move but the EKF says the
    car is not moving. Caller keeps the curvature (wz = v_out * k)."""

    def __init__(self, step=0.15, every_s=0.4, window_s=0.5, still_m=0.03, decay=1.0, max_speed=1.3):
        self.step, self.every_s, self.window_s, self.still_m = step, every_s, window_s, still_m
        self.decay, self.max_speed = decay, max_speed
        self.boost = 0.0
        self.hist = []
        self.last_raise = None
        self.moving_since = None

    def reset(self):
        self.boost, self.hist, self.moving_since = 0.0, [], None

    def update(self, t, x, y, v_cmd):
        if v_cmd <= 0:
            self.reset()
            return v_cmd
        if self.moving_since is None:
            self.moving_since = t
        self.hist.append((t, x, y))
        while len(self.hist) > 1 and t - self.hist[1][0] >= self.window_s:
            self.hist.pop(0)
        t0, x0, y0 = self.hist[0]
        full = t - t0 >= self.window_s * 0.9 and t - self.moving_since >= self.window_s + 0.3
        moved = math.hypot(x - x0, y - y0)
        if full and moved < self.still_m:
            if self.last_raise is None or t - self.last_raise >= self.every_s:
                self.boost += self.step
                self.last_raise = t
        elif full and self.boost > 0:
            dt = t - self.hist[-2][0] if len(self.hist) > 1 else 0.0
            self.boost = max(0.0, self.boost - self.decay * dt)
        self.boost = min(self.boost, max(0.0, self.max_speed - v_cmd))
        return v_cmd + self.boost


def field_obstacles(posts=(), blocks_cfg=None, layout=''):
    """Planning boxes (cx, cy, yaw, length, width): U posts as full rectangles, announced cinder blocks."""
    boxes = []
    for p in posts:
        yaw = math.atan2(p['outward'][1], p['outward'][0]) if 'outward' in p else p.get('yaw', 0.)
        boxes.append((p['center'][0], p['center'][1], yaw, p.get('depth_m', .41), p.get('width_m', .82)))
    if layout and blocks_cfg:
        size = blocks_cfg['block_size_m']
        boxes += [(b['x'], b['y'], b['yaw_rad'], size['length'], size['width']) for b in blocks_cfg['layouts'][layout]]
    return boxes


# ------------------------------------------------------------------------------------------------ ROS node
def main():
    import csv
    import json
    import os
    import threading
    import time
    from pathlib import Path

    import rclpy
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.time import Time
    from geometry_msgs.msg import TwistStamped
    from nav2_msgs.action import NavigateToPose
    from nav2_msgs.msg import SpeedLimit
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    class GoalFollowerNode(Node):
        def __init__(self):
            super().__init__('goal_follower')
            defaults = FollowerConfig()
            for k, v in vars(defaults).items():
                self.declare_parameter(k, float(v) if isinstance(v, float) else v)
            # crab_dodge (2026-12-10, Johnny: Friday Trader): pass_planner.CrabDodge (FRIDAY_V5) on routed legs, cmd_vel
            # linear.y; needs car.launch allow_crab:=true and event_runner allow_crab_nav. Launch: trader_crab_dodge.
            for k, v in (('posts_file', ''), ('blocks_file', ''), ('block_layout', ''), ('stall_boost', True), ('crab_dodge', False),
                         ('max_boost_speed', 1.3), ('rate_hz', 20.0), ('global_frame', 'map'), ('log_dir', '~/test_logs')):
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            cfg = FollowerConfig(**{k: g(k) for k in vars(defaults)})
            posts = json.loads(Path(g('posts_file')).read_text()) if g('posts_file') else []
            layout = g('block_layout')
            blocks = None
            if layout:
                bf = g('blocks_file') or os.path.join(os.path.dirname(g('posts_file')), 'event_blocks.json')
                blocks = json.loads(Path(bf).read_text())
            obstacles = field_obstacles(posts, blocks, layout)
            self.follower = Follower(cfg, obstacles)
            self.dodge = None
            if g('crab_dodge'):
                from robot_navigation.pass_planner import CrabDodge
                self.dodge = CrabDodge(obstacles, posts)
            self.game = None            # crab dodge clock: (monotonic receipt, referee elapsed_s) from event_runner
            self.crab_warned = 0.
            # Live tuning on the car (J44, 2026-12-09): `ros2 param set /goal_follower max_lat_accel 1.2` changes the
            # running follower's config (FollowerConfig fields only; a same-type value, applied at the next tick).
            from rcl_interfaces.msg import SetParametersResult

            def on_set(params):
                for prm in params:
                    if prm.name in vars(defaults):
                        old = getattr(self.follower.cfg, prm.name)
                        if not isinstance(prm.value, type(old)):
                            return SetParametersResult(successful=False, reason=f'{prm.name} must be {type(old).__name__}')
                for prm in params:
                    if prm.name in vars(defaults):
                        setattr(self.follower.cfg, prm.name, prm.value)
                        self.get_logger().info(f'follower {prm.name} = {prm.value}')
                return SetParametersResult(successful=True)
            self.add_on_set_parameters_callback(on_set)
            self.boost = StallBoost(max_speed=g('max_boost_speed')) if g('stall_boost') else None
            self.frame = g('global_frame')
            self.lock = threading.Lock()
            self.active = None          # goal handle being driven
            self.outcome = {}           # goal handle id -> 'SUCCEEDED' / 'ABORTED: ...' / 'CANCELED' / 'PREEMPTED'
            self.speed_limit = 0.
            self.v_meas = 0.
            self.odom_wall = -math.inf
            self.status = {}
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            group = ReentrantCallbackGroup()
            self.cmd = self.create_publisher(TwistStamped, 'cmd_vel', 10)
            self.state_pub = self.create_publisher(String, 'goal_follower/status', 10)
            self.create_subscription(SpeedLimit, 'speed_limit', self.on_limit, 10)
            self.create_subscription(Odometry, 'odometry/filtered', self.on_odom, 10)
            self.create_subscription(String, 'drive/status', self.on_status, 10)
            if self.dodge is not None:
                self.create_subscription(String, 'perception/tracks', self.on_tracks, 10)
                self.create_subscription(String, '/simulation/game_status', self.on_game, 10)
            self.server = ActionServer(self, NavigateToPose, 'navigate_to_pose', execute_callback=self.execute,
                                       goal_callback=lambda _: GoalResponse.ACCEPT,
                                       cancel_callback=lambda _: CancelResponse.ACCEPT,
                                       handle_accepted_callback=self.accepted, callback_group=group)
            self.create_timer(1.0 / g('rate_hz'), self.tick, callback_group=group)
            logdir = os.path.expanduser(g('log_dir'))
            os.makedirs(logdir, exist_ok=True)
            self.log_path = os.path.join(logdir, time.strftime('goal_follower_%Y%m%d_%H%M%S.csv'))
            self.log_f = open(self.log_path, 'w', newline='')
            self.log = csv.writer(self.log_f)
            self.log.writerow(['t', 'state', 'gx', 'gy', 'gyaw', 'x', 'y', 'yaw', 'd', 'v_meas', 'v_plan', 'v_cmd',
                               'curv', 'boost', 'limit', 'throttle', 'steering', 'clear_ahead', 'reason'])
            self.t0 = time.monotonic()
            self.get_logger().info(f'goal follower: {len(obstacles)} planning obstacles (block layout '
                                   f'{layout or "none"}), max {cfg.max_speed} m/s, plan radius {cfg.plan_radius} m, '
                                   f'log {self.log_path}')

        def on_limit(self, m):
            self.speed_limit = m.speed_limit if not m.percentage else self.follower.cfg.max_speed * m.speed_limit / 100

        def on_odom(self, m):
            self.v_meas, self.odom_wall = m.twist.twist.linear.x, time.monotonic()

        def on_tracks(self, m):
            try:
                d = json.loads(m.data)
                st = d.get('stamp')
                self.dodge.update_tracks(time.monotonic(), d.get('tracks', []),
                                         float(st) if isinstance(st, (int, float)) else None)
            except (ValueError, AttributeError):
                pass

        def on_game(self, m):
            try:
                e = json.loads(m.data).get('elapsed_s')
                if isinstance(e, (int, float)) and math.isfinite(e):
                    self.game = (time.monotonic(), float(e))
            except (ValueError, AttributeError):
                pass

        def match_time(self, now):
            """The referee clock (one per heat, as trader2d's run.t); None without a fresh game status."""
            if self.game is None or now - self.game[0] > 1.0:
                return None
            return self.game[1] + (now - self.game[0])

        def crab_lock(self, now):
            """(available, lock rad): the base allows crab (drive/status crab_deg not null) and its smallest crab lock."""
            st = self.status
            if st.get('crab_deg') is None:
                if now - self.crab_warned > 10.:
                    self.crab_warned = now
                    self.get_logger().warning('crab_dodge is on but the base does not allow crab (car.launch allow_crab:=true?): '
                                              'no dodging')
                return False, None
            from robot_navigation.pass_planner import crab_lock_rad
            return True, crab_lock_rad(st)

        def on_status(self, m):
            try:
                self.status = json.loads(m.data)
            except ValueError:
                pass

        def accepted(self, handle):
            with self.lock:
                preempt = self.active is not None and self.active.is_active
                if preempt:
                    self.outcome[id(self.active)] = 'PREEMPTED'
                self.active = handle
                p = handle.request.pose.pose
                yaw = math.atan2(2 * (p.orientation.w * p.orientation.z + p.orientation.x * p.orientation.y),
                                 1 - 2 * (p.orientation.y ** 2 + p.orientation.z ** 2))
                self.follower.set_goal((p.position.x, p.position.y, yaw))
                if self.boost and not preempt:   # the Hunter replaces goals ~1/s: keep a grass stall boost
                    self.boost.reset()
                self.get_logger().info(f'goal ({p.position.x:.2f}, {p.position.y:.2f}, {math.degrees(yaw):.0f} deg)')
            handle.execute()

        def execute(self, handle):
            while rclpy.ok():
                with self.lock:
                    out = self.outcome.pop(id(handle), None)
                    if out is None and handle.is_cancel_requested:
                        out = 'CANCELED'
                        if self.active is handle:
                            self.active = None
                            self.follower.clear()
                            self.stop()
                if out is not None:
                    break
                time.sleep(0.02)
            result = NavigateToPose.Result()
            if out == 'SUCCEEDED':
                handle.succeed()
            elif out == 'CANCELED':
                handle.canceled()
            else:
                self.get_logger().warning(f'goal ended: {out}')
                handle.abort()
            return result

        def pose(self):
            tr = self.tf.lookup_transform(self.frame, 'base_link', Time())
            q, t = tr.transform.rotation, tr.transform.translation
            return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        def stop(self):
            self.send(0., 0.)

        def send(self, v, wz, vy=0.):
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_link'
            m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = float(v), float(vy), float(wz)
            self.cmd.publish(m)

        def tick(self):
            with self.lock:
                handle = self.active
                if handle is None:
                    return
                now = time.monotonic()
                try:
                    if now - self.odom_wall > 0.3:
                        raise ValueError('no fresh /odometry/filtered')
                    x, y, yaw = self.pose()
                except Exception as exc:      # no pose: stop, keep the goal (event_node has its own leases)
                    self.stop()
                    self.state_pub.publish(String(data=json.dumps(dict(state='NO_POSE', why=str(exc)))))
                    return
                st = self.status
                self.follower.note_blocked(now, (st.get('clear_ahead') or 0.) if st.get('safety_stop') else None)
                safety = str(self.status.get('reason', '')).startswith('Safety')
                v, k, state = self.follower.command((x, y, yaw), self.v_meas, self.speed_limit, now, blocked=safety)
                v_out = v
                vy = 0.
                dodge = None
                if self.dodge is not None and state == 'DRIVING' and self.follower.goal is not None:
                    crab, lock = self.crab_lock(now)
                    dodge = self.dodge.command(now, self.match_time(now) if crab else None, (x, y, yaw), self.v_meas,
                                               self.follower.goal, v, self.speed_limit, bool(st.get('safety_stop')), lock)
                if dodge is not None:
                    v_out, k, vy = dodge
                    if self.boost:
                        self.boost.reset()
                elif self.boost and state == 'DRIVING' and not safety:
                    v_out = self.boost.update(now, x, y, v)
                elif self.boost:
                    self.boost.reset()
                if state in ('SUCCEEDED',) or state.startswith('ABORTED'):
                    self.stop()
                    self.outcome[id(handle)] = state
                    self.active = None
                else:
                    self.send(v_out, v_out * k, vy)
                g = self.follower.goal or (math.nan, math.nan, None)
                d = math.hypot(g[0] - x, g[1] - y)
                self.state_pub.publish(String(data=json.dumps(dict(
                    state=state, goal=[round(g[0], 2), round(g[1], 2)], d=round(d, 2), v=round(v_out, 2),
                    curvature=round(k, 2), boost=round(self.boost.boost if self.boost else 0., 2),
                    **(dict(crab_vy=round(vy, 3), dodge=self.dodge.pp.state) if self.dodge is not None else {})))))
                self.log.writerow([round(now - self.t0, 3), state, round(g[0], 3), round(g[1], 3),
                                   None if g[2] is None else round(g[2], 3), round(x, 3), round(y, 3), round(yaw, 3),
                                   round(d, 3), round(self.v_meas, 3), round(v, 3), round(v_out, 3), round(k, 3),
                                   round(self.boost.boost if self.boost else 0., 3), self.speed_limit,
                                   self.status.get('throttle'), self.status.get('steering'),
                                   self.status.get('clear_ahead'), self.status.get('reason')])

    rclpy.init()
    node = GoalFollowerNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
            node.log_f.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
