"""Escape route for a discovered Evader: simulate the chase along many routes, take the one that keeps the Hunter off.

evader.plan_escape treats the Hunter as a fixed point with a time margin, so against a Hunter that comes straight at us
every long way round looks late and it can pick the short way past the Hunter (match2d strong_hybrid, 2026-12-09: 13 of
33 losses were hit head-on within 4 s of FLEE). Here both cars move: ours along the candidate (turn radius,
acceleration), the Hunter in pursuit (differential drive, turn-rate limit), once aiming at us and once at a lead point.
A candidate's score is its worst case over the pursuers. Off unless Evader(flee_rollout=True)."""
import math

import numpy as np


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def pursue(h, target, dt, speed, yaw_rate=2.5, accel=1.5):
    """One step of a pursuer h = (x, y, yaw, v) (arrays or floats) toward target (x, y)."""
    x, y, yaw, v = h
    err = wrap(np.arctan2(target[1] - y, target[0] - x) - yaw)
    yaw = yaw + np.clip(err, -yaw_rate * dt, yaw_rate * dt)
    want = speed * np.clip(np.cos(err), 0., 1.)
    v = v + np.clip(want - v, -2 * accel * dt, accel * dt)
    return x + v * np.cos(yaw) * dt, y + v * np.sin(yaw) * dt, yaw, v


def simulate(pose, v0, hunter, routes, home, speed, hunter_speeds=(1.35,), leads=(0., 1.5), hit_m=.85, turn_radius=.6,
             accel=1., dt=.2, horizon_s=24., clear_m=2.):
    """Score (higher is better) of each route (list of 1-3 waypoints, all the same scene) -> numpy array.

    Survived: closest approach to the Hunter before the safe zone (capped at clear_m) minus a little for time.
    Caught: -10 + the time it took, so with no safe route the one that lasts longest wins."""
    n, sx, sy = len(routes), *home
    k = max(len(r) for r in routes)
    wp = np.array([[r[min(i, len(r) - 1)] for i in range(k)] for r in routes], float)   # last waypoint repeated
    models = [(s, ld) for s in hunter_speeds for ld in leads]
    m = len(models)
    hs = np.repeat([s for s, _ in models], n)
    ld = np.repeat([q for _, q in models], n)
    wp = np.tile(wp, (m, 1, 1))
    N = n * m
    x, y, yaw, v = (np.full(N, float(q)) for q in (*pose, max(0., v0)))
    h = tuple(np.full(N, float(q)) for q in hunter)
    idx, rows = np.zeros(N, int), np.arange(N)
    closest = np.full(N, np.inf)
    end = np.full(N, np.inf)        # time of reaching the zone or being hit
    caught = np.zeros(N, bool)
    for i in range(int(horizon_s / dt)):
        t = (i + 1) * dt
        q = wp[rows, idx]
        idx = np.where((np.hypot(q[:, 0] - x, q[:, 1] - y) < .6) & (idx < k - 1), idx + 1, idx)
        q = wp[rows, idx]
        err = wrap(np.arctan2(q[:, 1] - y, q[:, 0] - x) - yaw)
        v = np.minimum(speed, v + accel * dt)
        dyaw = v * dt / turn_radius
        yaw = yaw + np.clip(err, -dyaw, dyaw)
        vx, vy = v * np.cos(yaw), v * np.sin(yaw)
        x, y = x + vx * dt, y + vy * dt
        d = np.hypot(h[0] - x, h[1] - y)
        lead = np.minimum(ld, d / hs)
        h = pursue(h, (x + vx * lead, y + vy * lead), dt, hs)
        d = np.hypot(h[0] - x, h[1] - y)
        live = np.isinf(end)
        closest = np.where(live, np.minimum(closest, d), closest)
        hit = live & (d < hit_m)
        caught |= hit
        home_free = live & ~hit & (x * sx < -.05) & (y * sy < -.05)
        end = np.where(hit | home_free, t, end)
        if not np.isinf(end).any():
            break
    late = np.isinf(end)
    t_end = np.where(late, horizon_s, end)
    score = np.where(caught, -10. + .1 * t_end, np.minimum(closest, clear_m) - .03 * t_end - 1. * late)
    return score.reshape(m, n).min(axis=0)


def candidates(pose, home, limit=13.6, directions=16, radii=(2.5, 5., 8.)):
    """Routes [goal] and [via, goal]: vias on rings around us, goals just inside the safe zone along both its edges."""
    sx, sy = home
    edge = (.8, 4., 8., 11., 13.)
    goals = [(-sx * a, -sy * .8) for a in edge] + [(-sx * .8, -sy * a) for a in edge[1:]]
    out = [[g] for g in goals]
    for r in radii:
        for i in range(directions):
            a = pose[2] + 2 * math.pi * i / directions
            p = (pose[0] + r * math.cos(a), pose[1] + r * math.sin(a))
            if max(abs(p[0]), abs(p[1])) <= limit:
                out += [[p, g] for g in goals]
    return out
