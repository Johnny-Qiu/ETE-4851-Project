"""Sampled-arc passing planner for routed legs (Event 4 Trader). Pure logic, default OFF, not wired into any launch.

When a tracked rival is predicted (constant velocity) close to our path in the next seconds, sample short
(vx, vy, wz) actions from three drive modes, roll them out against the rivals' predicted footprints, the posts and the
blocks, and return the cheapest first command. Otherwise (or if every action collides) return None and the caller keeps
its pure-pursuit command and the base_node reflex.

Modes (drive_model.py, 4WS car, axles at +-wheelbase/2):
  opp   opposite phase: curvature k up to 1/min_radius, vy = 0 (what the follower uses today)
  front front axle only, rear centred (Event 2 mode): k up to 1/front_radius (0.79 m), rear scrub
  crab  same phase: heading constant (wz = 0), travel direction d off the heading, vy = vx tan(d), |d| <= lock
        (15.84 deg: 0.28 m sideways per metre forward, so a 0.6 m sidestep costs about 2.1 m)

Footprints are circle chains (conservative by a few cm); `plan` costs are: hard collision, clearance under
`clearance_m`, progress to the goal, mode switches and slowing down.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

MODES = ('opp', 'crab', 'front')


@dataclass
class PassConfig:
    enabled: bool = False
    modes: tuple = MODES
    horizon_s: float = 2.0
    step_s: float = 0.1
    trigger_m: float = 3.0           # a rival predicted within this of our path in the next trigger_horizon_s
    trigger_horizon_s: float = 4.0   # an oncoming rival (closing speed up to ~1.5 m/s) must be seen this early
    path_reach_m: float = 4.0        # the stretch of our path (towards the goal) checked for conflicts
    clearance_m: float = 0.4
    corridor_m: float = 0.6          # a rival's travel corridor: its footprint swept this far ahead stays clear
    lock_rad: float = math.radians(15.84)
    min_radius_m: float = 0.55       # opposite-phase radius the sim/Trader use (0.40 m physical)
    front_radius_m: float = 0.79
    speeds: tuple = (0.4, 0.7, 1.0)
    n_curv: int = 7
    n_crab: int = 5
    car_length: float = 0.42
    car_width: float = 0.30
    w_progress: float = 1.0
    w_clear: float = 3.0
    w_switch: float = 0.4
    w_slow: float = 0.3
    no_go_staging_m: float = 3.5     # never within this of the next staging point
    no_go_post_m: float = 2.0        # never start within this of ANY post opening
    end_clear_m: float = 0.5         # reject a rollout that ends within this of a post or block
    side_margin_m: float = 0.3       # offset = rival half width + our half width + this (not a fixed sidestep)
    fixed_offset_m: float = 0.0      # > 0: a fixed sidestep (the comparison arm) instead of one sized to the rival
    open_ground_m: float = 0.8       # start only if the straight stretch ahead keeps this from every post/block: the follower
                                     # routes AROUND obstacles, the planner's reference is a straight line to the goal
    max_offset_m: float = 1.5        # hard cap off the follower's path
    rejoin_cost_m: float = 0.8       # lateral distance from the path beyond which the cost grows
    behind_m: float = 0.5            # return only once the rival is this far behind our rear axle
    return_sweep_s: float = 1.2      # the return crab must be clear of predicted rivals for this long
    veto_hold_s: float = 0.4         # a rollout veto must persist this long before the pass is abandoned (tracker flicker)
    min_start_gap_m: float = 1.2     # never start a pass with a rival this close (start-area scrums)
    strict_trigger: bool = False     # v5 (Johnny 2026-12-09): ONLY (1) a slower robot ahead going the same way, (2) an oncoming one
    min_start_t: float = 0.0         # v5: never before this match time (20 s)
    corridor_half_m: float = 0.8     # v5: 'in the path corridor' = lateral offset from our path line below this
    closing_margin_mps: float = 0.15 # v5: same-direction case needs our speed > its speed + this
    ttc_s: float = 4.0               # v5: oncoming case needs time to contact below this
    hold_in_base: bool = False       # v5: the base_node crab_hold keeps the heading, so the planner sends wz = 0 while crabbing
    latch_s: float = 5.0             # disabled this long after a reflex stop / no progress while passing
    kp_lat: float = 2.0              # lateral offset controller (1/s)
    kp_head: float = 1.5             # heading hold while crabbing (1/s)
    # T2 review fault 3 (2026-12-10): a pass must end. 0 / negative = off (the v4/v5 benches)
    max_pass_s: float = 0.0          # give the leg back to the follower after this long in a pass
    end_past_goal_m: float = -1.0    # ... or once we are within this of the goal along the pass line (or past it)
    start_heading_max_rad: float = 0.0   # start only with the heading within this of the line to the goal (crab holds it)
    abreast_tol_m: float = 0.08      # OUT -> ABREAST within this of the target offset


def _circles(cx, cy, yaw, length, width, extra=0.0):
    """Circle chain along the long axis covering the box: [(x, y, r)]."""
    r = width / 2 * 1.1 + extra
    n = max(2, int(math.ceil(length / (1.4 * r))) + 1)
    c, s = math.cos(yaw), math.sin(yaw)
    half = max(0.0, length / 2 - width / 2)
    return [(cx + c * u, cy + s * u, r) for u in (-half + 2 * half * i / (n - 1) for i in range(n))]


def _gap_circle_box(x, y, r, box):
    """Distance from a circle to an oriented box (cx, cy, yaw, length, width, ...): < 0 = overlap."""
    bx, by, byaw, bl, bw = box[:5]
    c, s = math.cos(byaw), math.sin(byaw)
    dx, dy = x - bx, y - by
    u, v = dx * c + dy * s, -dx * s + dy * c
    qx, qy = max(-bl / 2, min(bl / 2, u)), max(-bw / 2, min(bw / 2, v))
    return math.hypot(u - qx, v - qy) - r


def predict(rv, t):
    """A rival's (x, y, yaw) t seconds ahead: unicycle / CTRV (Johnny 2026-12-10 06:30: every other robot is differential
    drive, heading = its velocity direction, no sideways motion, straight or long curves). rv['wz'] (rad/s, from
    CrabDodge's fit) = turn rate; absent or ~0 = straight at constant velocity (the v4/v5 model)."""
    vx, vy = rv['vx'], rv['vy']
    sp = math.hypot(vx, vy)
    w = rv.get('wz', 0.0) or 0.0
    if sp < 0.05:
        return rv['x'], rv['y'], rv['yaw']
    h = math.atan2(vy, vx)
    if abs(w) < 1e-3:
        return rv['x'] + vx * t, rv['y'] + vy * t, h
    return (rv['x'] + sp / w * (math.sin(h + w * t) - math.sin(h)),
            rv['y'] - sp / w * (math.cos(h + w * t) - math.cos(h)), h + w * t)


def _polyfit(ts, vs, deg):
    """Least-squares polynomial (deg 1 or 2) through (ts, vs), ts centred by the caller. -> coefficients c0, c1[, c2]."""
    n = deg + 1
    A = [[sum(t ** (i + j) for t in ts) for j in range(n)] for i in range(n)]
    r = [sum(v * t ** i for t, v in zip(ts, vs)) for i in range(n)]
    for i in range(n):                                       # Gauss-Jordan, n <= 3
        piv = max(range(i, n), key=lambda k: abs(A[k][i]))
        if abs(A[piv][i]) < 1e-12:
            return None
        A[i], A[piv], r[i], r[piv] = A[piv], A[i], r[piv], r[i]
        for k in range(n):
            if k != i:
                f = A[k][i] / A[i][i]
                A[k] = [x - f * y for x, y in zip(A[k], A[i])]
                r[k] -= f * r[i]
    return [r[i] / A[i][i] for i in range(n)]


def ctrv_fit(hist):
    """Fit [(t, x, y)] (oldest first) over the whole window with x(t), y(t) least-squares polynomials (position noise
    averages out; T2 re-review: step headings with 2-3 cm noise rejected real robots). A line (constant velocity) is
    used unless the quadratic (a curve: a turn rate) cuts the residual clearly. -> (speed, heading and turn rate at the
    newest sample, rms position residual m), or None with fewer than 4 samples."""
    if len(hist) < 4:
        return None
    tn = hist[-1][0]
    ts = [h[0] - tn for h in hist]
    xs, ys = [h[1] for h in hist], [h[2] for h in hist]

    def rms(cx, cy):
        e = sum((sum(c * t ** i for i, c in enumerate(cx)) - x) ** 2 + (sum(c * t ** i for i, c in enumerate(cy)) - y) ** 2
                for t, x, y in zip(ts, xs, ys))
        return math.sqrt(e / len(ts))

    lx, ly = _polyfit(ts, xs, 1), _polyfit(ts, ys, 1)
    if lx is None or ly is None:
        return None
    r1 = rms(lx, ly)
    vx, vy, w = lx[1], ly[1], 0.0
    r = r1
    if len(hist) >= 6:
        qx, qy = _polyfit(ts, xs, 2), _polyfit(ts, ys, 2)
        if qx is not None and qy is not None:
            r2 = rms(qx, qy)
            if r2 < 0.6 * r1 and r1 > 0.01:                  # clearly curved: CTRV turn rate from the quadratic
                vx, vy = qx[1], qy[1]
                sp2 = vx * vx + vy * vy
                w = (vx * 2 * qy[2] - vy * 2 * qx[2]) / sp2 if sp2 > 1e-6 else 0.0
                r = r2
    return math.hypot(vx, vy), math.atan2(vy, vx), w, r


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


class PassPlanner:
    def __init__(self, cfg: PassConfig | None = None):
        self.cfg = cfg or PassConfig()
        self.last_mode = 'opp'
        self.calls = 0
        self.used = 0
        self.mode_steps = {m: 0 for m in MODES}
        self.state = 'IDLE'            # IDLE -> OUT -> ABREAST -> RETURN -> IDLE (hand back to the follower)
        self.ref = None                # (x0, y0, ux, uy): the follower's path stand-in for this pass
        self.target_e = 0.0
        self.mode = 'crab'
        self.latched_until = -math.inf
        self.veto_since = None
        self.last_out = None
        self.passes = 0
        self.aborts = 0
        self.max_offset = 0.0
        self.pass_t0 = None
        self.timeouts = 0

    def conflict(self, pose, goal, rivals):
        """Some rival, extrapolated at constant velocity over the horizon, comes within trigger_m of the straight
        segment from us towards the goal (the next 3 m: our path stand-in)."""
        cfg = self.cfg
        d = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
        if d < 1e-6:
            return False
        reach = min(d, cfg.path_reach_m)
        ex, ey = pose[0] + (goal[0] - pose[0]) / d * reach, pose[1] + (goal[1] - pose[1]) / d * reach
        for rv in rivals:
            for k in range(int(cfg.trigger_horizon_s / 0.5) + 1):
                t = k * 0.5
                px, py, _ = predict(rv, t)
                if _seg_dist(px, py, pose[0], pose[1], ex, ey) < cfg.trigger_m * 0.5 + rv['width'] / 2 + cfg.car_width / 2:
                    return True
        return False

    def _strict_case(self, pose, goal, speed, rivals):
        """v5 trigger: a rival ahead inside the path corridor that is (1) going the same way and slower than us by more
        than closing_margin_mps, or (2) oncoming with a time to contact under ttc_s. Stationary robots are neither."""
        cfg = self.cfg
        d = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
        if d < 1e-6:
            return False
        u = ((goal[0] - pose[0]) / d, (goal[1] - pose[1]) / d)
        v = max(speed, 0.3)
        for rv in rivals:
            dx, dy = rv['x'] - pose[0], rv['y'] - pose[1]
            s_r, e_r = dx * u[0] + dy * u[1], -dx * u[1] + dy * u[0]
            va = rv['vx'] * u[0] + rv['vy'] * u[1]
            vl = -rv['vx'] * u[1] + rv['vy'] * u[0]
            gap = s_r - rv['length'] / 2 - cfg.car_length / 2
            if gap <= 0 or s_r > cfg.path_reach_m + 2.0:
                continue
            # lateral position when we reach it, so a crossing robot far to the side does not count
            t_c = gap / max(0.2, v - va)
            if abs(e_r + vl * min(t_c, cfg.ttc_s)) > cfg.corridor_half_m:
                continue
            if va > 0.05 and v > va + cfg.closing_margin_mps:
                return True                                  # (1) slower, same direction
            if va < -0.05 and t_c < cfg.ttc_s:
                return True                                  # (2) oncoming
        return False

    def actions(self):
        cfg = self.cfg
        out = []
        for mode in cfg.modes:
            for vx in cfg.speeds:
                if mode == 'crab':
                    for i in range(cfg.n_crab):
                        d = cfg.lock_rad * (-1 + 2 * i / (cfg.n_crab - 1))
                        out.append((mode, vx, 0.0, vx * math.tan(d)))
                else:
                    kmax = 1 / (cfg.min_radius_m if mode == 'opp' else cfg.front_radius_m)
                    for i in range(cfg.n_curv):
                        out.append((mode, vx, kmax * (-1 + 2 * i / (cfg.n_curv - 1)), 0.0))
        return out

    def rollout_cost(self, pose, goal, act, rivals, boxes):
        cfg = self.cfg
        mode, vx, k, vy = act
        x, y, th = pose
        worst = math.inf
        for i in range(1, int(round(cfg.horizon_s / cfg.step_s)) + 1):
            t = i * cfg.step_s
            c, s = math.cos(th), math.sin(th)
            x += (vx * c - vy * s) * cfg.step_s
            y += (vx * s + vy * c) * cfg.step_s
            th += vx * k * cfg.step_s
            mine = _circles(x, y, th, cfg.car_length, cfg.car_width)
            for rv in rivals:
                px, py, yaw = predict(rv, t)
                sp = math.hypot(rv['vx'], rv['vy'])
                theirs = _circles(px, py, yaw, rv['length'], rv['width'])
                if sp > 0.05:      # the corridor it is about to drive through
                    theirs += _circles(px + math.cos(yaw) * cfg.corridor_m, py + math.sin(yaw) * cfg.corridor_m, yaw,
                                       rv['length'], rv['width'])
                for ax, ay, ar in mine:
                    for bx, by, br in theirs:
                        worst = min(worst, math.hypot(ax - bx, ay - by) - ar - br)
            for b in boxes:
                if math.hypot(b[0] - x, b[1] - y) < 2.0:
                    for ax, ay, ar in mine:
                        worst = min(worst, _gap_circle_box(ax, ay, ar, b))
            if worst <= 0:
                return None
        cost = cfg.w_progress * (math.hypot(goal[0] - x, goal[1] - y) - math.hypot(goal[0] - pose[0], goal[1] - pose[1]))
        cost += cfg.w_slow * (1.0 - vx)
        if worst < cfg.clearance_m:
            cost += cfg.w_clear * (cfg.clearance_m - worst) / cfg.clearance_m
        if mode != self.last_mode:
            cost += cfg.w_switch
        return cost

    def plan(self, pose, goal, rivals, boxes):
        """-> (v, curvature, vy, mode) for the cheapest collision-free action, or None (keep pure pursuit)."""
        self.calls += 1
        best = None
        for act in self.actions():
            c = self.rollout_cost(pose, goal, act, rivals, boxes)
            if c is not None and (best is None or c < best[0]):
                best = (c, act)
        if best is None:
            return None
        mode, vx, k, vy = best[1]
        self.last_mode = mode
        self.used += 1
        self.mode_steps[mode] += 1
        return vx, k, vy, mode


    # ------------------------------------------------------------ the pass (state machine)
    def _frame(self, x, y):
        x0, y0, ux, uy = self.ref
        dx, dy = x - x0, y - y0
        return dx * ux + dy * uy, -dx * uy + dy * ux          # along, lateral (left +)

    def latch(self, t):
        if self.state != 'IDLE':
            self.aborts += 1
        self.state = 'IDLE'
        self.latched_until = t + self.cfg.latch_s

    def step(self, t, pose, goal, speed, rivals, boxes, posts_xy=()):
        """One control tick on a routed leg. -> (v, curvature, vy, mode) while a pass is running, else None (the follower's
        own command stands). `speed` = the follower's commanded speed (full forward speed is kept)."""
        cfg = self.cfg
        if not cfg.enabled or t < self.latched_until or cfg.modes == ():
            return None
        x, y, th = pose
        if self.state == 'IDLE':
            if any(math.hypot(px - x, py - y) < cfg.no_go_post_m for px, py in posts_xy):
                return None
            if cfg.strict_trigger:
                if t < cfg.min_start_t or not self._strict_case(pose, goal, speed, rivals):
                    return None
            elif not self.conflict(pose, goal, rivals):
                return None
            if any(math.hypot(rv['x'] - x, rv['y'] - y) < cfg.min_start_gap_m for rv in rivals):
                return None
            d = math.hypot(goal[0] - x, goal[1] - y)
            if d < 1.5:
                return None
            ux0, uy0 = (goal[0] - x) / d, (goal[1] - y) / d
            if cfg.start_heading_max_rad > 0 and abs(math.atan2(math.sin(th - math.atan2(uy0, ux0)),
                                                              math.cos(th - math.atan2(uy0, ux0)))) > cfg.start_heading_max_rad:
                return None                                  # a held heading off the line would never settle on the offset
            for i in range(0, int(min(d, cfg.path_reach_m) / 0.25) + 1):     # open ground ahead? else the follower's routing rules
                px, py = x + ux0 * 0.25 * i, y + uy0 * 0.25 * i
                if any(_gap_circle_box(px, py, cfg.car_width / 2, b) < cfg.open_ground_m for b in boxes):
                    return None
            self.ref = (x, y, ux0, uy0)
            s_me, _ = self._frame(x, y)
            ahead = [rv for rv in rivals if self._frame(rv['x'], rv['y'])[0] > s_me - 0.2 and
                     math.hypot(rv['x'] - x, rv['y'] - y) < max(cfg.trigger_m + 1.0, cfg.trigger_horizon_s * max(
                         0.0, speed - (rv['vx'] * math.cos(math.atan2(goal[1] - y, goal[0] - x)) + rv['vy'] * math.sin(math.atan2(goal[1] - y, goal[0] - x)))))]
            if not ahead:
                self.ref = None
                return None
            rv = min(ahead, key=lambda r: math.hypot(r['x'] - x, r['y'] - y))
            # offset sized to the rival: its lateral position when we draw level, plus half widths and the margin
            s_r, e_r = self._frame(rv['x'], rv['y'])
            u = (self.ref[2], self.ref[3])
            vr_along = rv['vx'] * u[0] + rv['vy'] * u[1]
            vr_lat = -rv['vx'] * u[1] + rv['vy'] * u[0]
            t_ab = max(0.0, min(3.0, (s_r - s_me) / max(0.3, max(speed, 0.4) - vr_along)))
            e_at = e_r + vr_lat * t_ab
            need = cfg.fixed_offset_m or rv['width'] / 2 + cfg.car_width / 2 + cfg.side_margin_m
            side = min((e_at + need, e_at - need), key=abs)
            if abs(side) > cfg.max_offset_m:
                self.ref = None
                return None
            self.target_e = side
            self.mode = next((m for m in ('crab', 'opp', 'front') if m in cfg.modes), 'crab')
            self.state = 'OUT'
            self.passes += 1
            self.pass_t0 = t
        s_me, e_me = self._frame(x, y)
        v = max(0.4, min(1.0, speed))
        if abs(e_me) > cfg.max_offset_m + 0.1:          # hard cap
            self.latch(t)
            return None
        if cfg.max_pass_s > 0 and self.pass_t0 is not None and t - self.pass_t0 > cfg.max_pass_s:
            self.timeouts += 1
            self.latch(t)                                # too long: the follower takes the leg back
            return None
        if cfg.end_past_goal_m >= 0 and s_me >= self._frame(goal[0], goal[1])[0] - cfg.end_past_goal_m:
            self.state = 'IDLE'                          # at / past the goal along the line: hand back
            self.latched_until = t + 0.5
            return None
        # state transitions
        if self.state == 'OUT' and abs(e_me - self.target_e) < cfg.abreast_tol_m:
            self.state = 'ABREAST'
        if self.state in ('OUT', 'ABREAST'):
            gone = all(self._frame(rv['x'], rv['y'])[0] + rv['length'] / 2 < s_me - cfg.car_length / 2 - cfg.behind_m
                       for rv in rivals) if rivals else True
            if gone and self.state == 'ABREAST' and self._return_clear(pose, v, rivals, boxes):
                self.state = 'RETURN'
                self.target_e = 0.0
        if self.state == 'RETURN' and abs(e_me) < 0.1:
            self.state = 'IDLE'                         # on the path again: hand back
            self.latched_until = t + 0.5
            return None
        if self.state == 'IDLE':
            return None
        out = self._command(pose, v)
        # a rollout of this command must not end within end_clear_m of a post or block, nor hit a rival
        if self.rollout_cost(pose, goal, (out[3], out[0], out[1], out[2]), rivals,
                             [b for b in boxes]) is None or self._ends_near(pose, out, boxes):
            if self.veto_since is None:
                self.veto_since = t
            if t - self.veto_since > cfg.veto_hold_s or self.last_out is None:
                self.veto_since = None
                self.last_out = None
                self.latch(t)
                return None
            return self.last_out                         # one noisy frame must not end the pass: keep the last good command
        self.veto_since = None
        self.last_out = out
        self.mode_steps[out[3]] += 1
        self.used += 1
        self.max_offset = max(self.max_offset, abs(e_me))
        return out

    def _command(self, pose, v):
        cfg = self.cfg
        x, y, th = pose
        _, e = self._frame(x, y)
        _, ux, uy = self.ref[0], self.ref[2], self.ref[3]
        path_yaw = math.atan2(uy, ux)
        err = self.target_e - e
        lim = v * math.tan(cfg.lock_rad)
        if self.mode == 'crab':
            vy = max(-lim, min(lim, cfg.kp_lat * err))
            dh = math.atan2(math.sin(th - path_yaw), math.cos(th - path_yaw))
            if cfg.hold_in_base:
                return v, 0.0, vy, 'crab'
            return v, max(-1 / cfg.min_radius_m, min(1 / cfg.min_radius_m, -cfg.kp_head * dh / max(v, 0.3))), vy, 'crab'
        # arcs: pure pursuit to a point 1.5 m ahead on the offset line
        la = 1.5
        s_me, _ = self._frame(x, y)
        tx = self.ref[0] + ux * (s_me + la) - uy * self.target_e
        ty = self.ref[1] + uy * (s_me + la) + ux * self.target_e
        al = math.atan2(ty - y, tx - x) - th
        al = math.atan2(math.sin(al), math.cos(al))
        kmax = 1 / (cfg.min_radius_m if self.mode == 'opp' else cfg.front_radius_m)
        return v, max(-kmax, min(kmax, 2 * math.sin(al) / la)), 0.0, self.mode

    def _return_clear(self, pose, v, rivals, boxes):
        cfg = self.cfg
        save = (self.target_e, self.state)
        self.target_e = 0.0
        try:
            out = self._command(pose, v)
            keep = cfg.horizon_s
            cfg.horizon_s = cfg.return_sweep_s
            try:
                return self.rollout_cost(pose, (pose[0], pose[1]), (out[3], out[0], out[1], out[2]), rivals, boxes) is not None
            finally:
                cfg.horizon_s = keep
        finally:
            self.target_e, self.state = save

    def _ends_near(self, pose, out, boxes):
        cfg = self.cfg
        v, k, vy, _ = out
        x, y, th = pose
        T = cfg.horizon_s
        c, s = math.cos(th), math.sin(th)
        ex, ey = x + (v * c - vy * s) * T, y + (v * s + vy * c) * T
        return any(_gap_circle_box(ex, ey, 0.0, b) < cfg.end_clear_m for b in boxes)


# ------------------------------------------------------------------------------------------- car glue (Friday crab dodge)
# Johnny 2026-12-10 04:00: the Friday Trader crab-dodges (1) a slower robot ahead going our way and (2) an oncoming one.
# These are the v5 settings benched in trader2d (realcar MODES['fri_pass_v5'], 6a8d75e); keep the two in step
# (simulation/trader2d/test_trader2d.py checks it). Kill switch: events_car.launch.py trader_crab_dodge:=false (default).
FRIDAY_V5 = dict(modes=('crab',), strict_trigger=True, min_start_t=20., hold_in_base=True, no_go_post_m=3.5,
                 open_ground_m=.35, end_clear_m=.25,
                 # T2 review fault 3: always ends (8 s, at the goal, heading within 8 deg of the line at the start)
                 max_pass_s=8., end_past_goal_m=.5, start_heading_max_rad=math.radians(8.), abreast_tol_m=.15)
CRAB_LOCK_DEG_FALLBACK = 15.84   # until base_node publishes the car's crab locks (/drive/status crab_lock_deg)


def lane_gap(xy, post, lane_m=1.0):
    """Distance from a point to a post's docking lane: the segment from the opening to lane_m past staging
    (the same function as simulation/trader2d/trader2d.lane_gap)."""
    ox, oy = post['opening']
    nx, ny = post['outward']
    sx, sy = post['staging'][:2]
    s = max(0., min(math.hypot(sx - ox, sy - oy) + lane_m, (xy[0] - ox) * nx + (xy[1] - oy) * ny))
    return math.hypot(xy[0] - (ox + nx * s), xy[1] - (oy + ny * s))


class CrabDodge:
    """goal_follower's crab dodge (what trader2d realcar's follower stand-in does with the pass planner, on the car's
    inputs). Rivals = /perception/tracks within track_range_m (map frame), dropped when older than track_max_age_s.
    A pass may start only on a DRIVING routed leg, away from every docking lane (>= 0.75 m) and from every staging
    point (>= no_go_staging_m; trader2d checks only the next one, the car does not know it, so this is stricter).
    It latches (latch_s) when the base_node reflex stops us or we make no progress for still_s while passing.
    T2 review fixes (2026-12-10): match_t is the referee clock (/simulation/game_status elapsed_s), never restarted
    inside a heat, None = no dodge; rivals must be confirmed moving tracks (moving_for >= min_moving_s, speed >=
    min_speed_mps; grass clutter flickers); lock_rad from base_node's crab locks.
    command() -> (v, curvature, vy) to send, or None (the follower's command stands)."""

    def __init__(self, boxes, posts, overrides=None, track_range_m=6.0, track_max_age_s=0.5, still_s=1.5,
                 min_length_m=0.45, min_width_m=0.30, min_moving_s=1.0, min_speed_mps=0.15, clutter_filter=True,
                 fit_s=1.2, min_fit_s=0.8, max_fit_rms_m=0.06, max_wz=0.8, box_margin_m=0.15):
        self.pp = PassPlanner(PassConfig(enabled=True, **dict(FRIDAY_V5 if overrides is None else overrides)))
        self.boxes = list(boxes)
        self.posts = [p for p in posts if 'opening' in p and 'outward' in p and 'staging' in p]
        self.posts_xy = [tuple(p['opening'][:2]) for p in self.posts] + [tuple(p['staging'][:2]) for p in self.posts]
        self.track_range_m, self.track_max_age_s, self.still_s = track_range_m, track_max_age_s, still_s
        self.min_length_m, self.min_width_m = min_length_m, min_width_m
        self.min_moving_s, self.min_speed_mps = min_moving_s, min_speed_mps
        self.fit_s, self.min_fit_s, self.max_fit_rms_m, self.max_wz = fit_s, min_fit_s, max_fit_rms_m, max_wz
        self.box_margin_m = box_margin_m
        self.hist = {}                                       # track id -> [(t, x, y)] over fit_s
        self.fits = {}                                       # track id -> ctrv_fit result of the newest tracks
        self.unpredictable = 0                               # moving tracks refused as not predictable (diagnostics)
        self.pass_rivals = {}                                # id -> last rival dict, while a pass runs
        self.clutter = None
        if clutter_filter:                                   # J36: grass clutter (the Trader line runs without the tracker's)
            try:
                from robot_perception.tracking import ClutterFilter
                self.clutter = ClutterFilter()
            except ImportError:
                pass
        self.tracks, self.tracks_t = [], -math.inf
        self.still = 0.0
        self.last_t = None
        self.steps = 0

    def update_tracks(self, t, tracks, stamp=None):
        """t = the clock command() gets; stamp = the tracks message's own stamp (their 'seen' times), default t."""
        tracks = list(tracks or [])
        if self.clutter is not None:
            try:
                tracks = self.clutter.filter(t if stamp is None else stamp, tracks)
            except (KeyError, TypeError, ValueError):
                pass                                         # not tracker dicts: unfiltered (the confirm rules still apply)
        self.tracks, self.tracks_t = tracks, t
        ts = t if stamp is None else stamp
        live = set()
        for k in tracks:
            try:
                key, x, y = k['id'], float(k['x']), float(k['y'])
            except (KeyError, TypeError, ValueError):
                continue
            live.add(key)
            h = self.hist.setdefault(key, [])
            if not h or ts > h[-1][0]:
                h.append((ts, x, y))
            while h and h[0][0] < ts - self.fit_s:
                h.pop(0)
        for key in list(self.hist):
            if key not in live:
                del self.hist[key]
        self.fits = {key: (ctrv_fit(h) if h and h[-1][0] - h[0][0] >= self.min_fit_s else None)
                     for key, h in self.hist.items()}

    def rivals(self, t, pose, active=False):
        """Rivals for the planner. Starting a pass (active False): only predictable ones (confirmed moving track,
        good CTRV fit). During a pass (T2 re-review): every tracked robot within range, a stopped one included, and a
        pass rival that vanished stays at its last position (still) until the pass ends."""
        if t - self.tracks_t > self.track_max_age_s:
            return [dict(r, vx=0., vy=0., wz=0.) for r in self.pass_rivals.values()] if active else []
        out = []
        for k in self.tracks:
            try:
                x, y = float(k['x']), float(k['y'])
            except (KeyError, TypeError, ValueError):
                continue
            if math.hypot(x - pose[0], y - pose[1]) >= self.track_range_m or k.get('known_post') or k.get('grey_block'):
                continue
            vx, vy = float(k.get('vx') or 0.), float(k.get('vy') or 0.)
            if active:                                       # during a pass: every tracked robot, moving or not
                out.append(self._rival(k, x, y, vx, vy, 0.0))
                continue
            if float(k.get('moving_for') or 0.) < self.min_moving_s or math.hypot(vx, vy) < self.min_speed_mps:
                continue                                     # not a confirmed moving robot (clutter, a parked robot)
            fit = self.fits.get(k.get('id'))
            if fit is None or fit[3] > self.max_fit_rms_m or abs(fit[2]) > self.max_wz or fit[0] < self.min_speed_mps:
                self.unpredictable += 1
                continue                                     # new / erratic / spinning: no dodge (the reflex brakes)
            sp = math.hypot(vx, vy)
            vx, vy = sp * math.cos(fit[1]), sp * math.sin(fit[1])   # heading = direction of travel, no sideways part
            out.append(self._rival(k, x, y, vx, vy, fit[2]))
        if active:                                           # a pass rival that dropped out of the tracks: where it was
            seen = {r['id'] for r in out}
            out += [dict(r, vx=0., vy=0., wz=0.) for key, r in self.pass_rivals.items() if key not in seen]
            for r in out:
                self.pass_rivals[r['id']] = r
        return out

    def _rival(self, k, x, y, vx, vy, wz):
        length, width = float(k.get('length') or 0.), float(k.get('width') or 0.)   # LiDAR sees one side only
        return dict(id=k.get('id'), x=x, y=y, yaw=float(k.get('yaw') or 0.), length=max(length, width, self.min_length_m),
                    width=max(min(length, width), self.min_width_m), vx=vx, vy=vy, wz=wz)

    def static_boxes(self, t, pose):
        """Still LiDAR tracks (blocks, parked robots, anything not moving) as obstacles for the start check and the
        rollouts: the Friday Trader line runs without a block layout, so self.boxes may not hold the blocks (trader2d
        gate seed 103 2026-12-10: the sidestep ran into a block, the reflex stopped us 5 cm short, the follower never
        recovered)."""
        if t - self.tracks_t > self.track_max_age_s:
            return []
        out = []
        for k in self.tracks:
            try:
                x, y = float(k['x']), float(k['y'])
                sp = math.hypot(float(k.get('vx') or 0.), float(k.get('vy') or 0.))
            except (KeyError, TypeError, ValueError):
                continue
            if k.get('known_post') or sp >= self.min_speed_mps or math.hypot(x - pose[0], y - pose[1]) >= self.track_range_m:
                continue
            out.append((x, y, float(k.get('yaw') or 0.), max(float(k.get('length') or 0.), .2) + .1,
                        max(float(k.get('width') or 0.), .2) + .1))   # LiDAR sees one side: +10 cm
        return out

    def may_pass(self, pose):
        cfg = self.pp.cfg
        if any(math.hypot(p['staging'][0] - pose[0], p['staging'][1] - pose[1]) < cfg.no_go_staging_m for p in self.posts):
            return False
        return all(lane_gap(pose[:2], p, 1.5) >= .75 for p in self.posts)

    def command(self, t, match_t, pose, v_meas, goal, follower_v, speed_limit, safety_stop, lock_rad=None):
        """t = monotonic seconds, match_t = referee seconds (None = unknown: no dodge), lock_rad = the base's crab lock."""
        pp = self.pp
        if match_t is None:
            if pp.state != 'IDLE':
                pp.state = 'IDLE'
            return None
        if lock_rad is not None and 0 < lock_rad < math.radians(45):
            pp.cfg.lock_rad = lock_rad
        dt = 0.0 if self.last_t is None else max(0.0, min(0.5, t - self.last_t))
        self.last_t = t
        active = pp.state != 'IDLE'
        self.still = self.still + dt if (active and abs(v_meas) < .05) else 0.
        if active and (safety_stop or self.still > self.still_s):
            pp.latch(match_t)
            self.still = 0.
            return None
        if not (active or self.may_pass(pose)):
            return None
        if not active:
            self.pass_rivals = {}
        rv = self.rivals(t, pose, active)
        m = self.box_margin_m          # pose error: the plan runs on the believed pose (gate seed 2: 0.1-0.4 m off, into a block)
        boxes = [(b[0], b[1], b[2], b[3] + 2 * m, b[4] + 2 * m) + tuple(b[5:]) for b in self.boxes + self.static_boxes(t, pose)]
        plan = pp.step(match_t, pose, goal, follower_v, rv, boxes, self.posts_xy)
        if not active and pp.state != 'IDLE':
            self.pass_rivals = {r['id']: r for r in rv}       # a pass started: remember who it is about
        if plan is None:
            if pp.state == 'IDLE':
                self.pass_rivals = {}
            return None
        pv, pk, pvy, _mode = plan
        v = min(pv, speed_limit) if speed_limit and speed_limit > 0 else pv
        self.steps += 1
        return v, pk, (pvy * v / pv if pv else 0.)


def crab_lock_rad(status):
    """The car's crab lock (rad) from a base_node /drive/status dict: the smallest of crab_lock_deg (the per-axle,
    per-direction locks of the 2026-12-09 re-tune once drive_setup.json carries them, else the geometry lock);
    CRAB_LOCK_DEG_FALLBACK without it."""
    locks = []
    for v in ((status or {}).get('crab_lock_deg') or []):
        try:
            v = float(v)
        except (TypeError, ValueError):
            continue
        if math.isfinite(v) and 0 < v < 45:
            locks.append(v)
    return math.radians(min(locks) if locks else CRAB_LOCK_DEG_FALLBACK)


def crab_ok(allowed, vx, vy, lock_rad=PassConfig.lock_rad):
    """event_node's gate for a nav command with linear.y: only with allow_crab_nav, and within the same-phase lock."""
    return bool(allowed) and abs(vy) <= abs(vx) * math.tan(lock_rad) + 1e-6
