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
    trigger_m: float = 3.0           # a rival predicted within this of our path in the next horizon_s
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

    def conflict(self, pose, goal, rivals):
        """Some rival, extrapolated at constant velocity over the horizon, comes within trigger_m of the straight
        segment from us towards the goal (the next 3 m: our path stand-in)."""
        cfg = self.cfg
        d = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
        if d < 1e-6:
            return False
        reach = min(d, 3.0)
        ex, ey = pose[0] + (goal[0] - pose[0]) / d * reach, pose[1] + (goal[1] - pose[1]) / d * reach
        for rv in rivals:
            for k in range(int(cfg.horizon_s / 0.5) + 1):
                t = k * 0.5
                px, py = rv['x'] + rv['vx'] * t, rv['y'] + rv['vy'] * t
                if _seg_dist(px, py, pose[0], pose[1], ex, ey) < cfg.trigger_m * 0.5 + rv['width'] / 2 + cfg.car_width / 2:
                    return True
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
                px, py = rv['x'] + rv['vx'] * t, rv['y'] + rv['vy'] * t
                sp = math.hypot(rv['vx'], rv['vy'])
                yaw = math.atan2(rv['vy'], rv['vx']) if sp > 0.05 else rv['yaw']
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
