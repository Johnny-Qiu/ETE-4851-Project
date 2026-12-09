"""C2 Evader early flee repro (CoppeliaSim simple_evader_typical_seed04_opp17, 2026-12-08): FLEE at 60.5 s,
"discovered: Hunter heading at us", while the scripted Hunter stood still at the origin (it spawns at 60 s and
scans until 63 s) = moved in the stationary minute.

match2d's ScanTracker (simulated C1 scan + the real robot_perception Kalman tracker) watches a Hunter that appears
at 60 s at 2.5-5.5 m in our front view and stands still until 63 s. The typical Evader (HIDE since 50.2 s) must not
flee. Prints the fraction of seeds that flee before 63 s.

    python johnny/test_logs/2026-12-08_evader_early_flee/repro.py [--n 300]
"""
import argparse
import math
import random
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'simulation' / 'match2d'))
from match2d import CarConfig, MatchConfig, ScanTracker, diff_car  # noqa: E402
from robot_navigation.evader import EVADER_PROFILES, Evader  # noqa: E402
from robot_navigation.event_common import Observation, Track  # noqa: E402


def one(seed, hunter_moves_at=63., hunter_speed=0., profile='typical', drift=0., partial=False):
    """Returns (flee time or None, reason, Hunter distance).

    drift: our odometry creeps this many m/s straight away from the Hunter while the car stands still (EKF / wheel
    slip after the stop pulse): the still Hunter's track then moves with us, so its velocity points at us.
    partial: the Hunter's first scan after it appears (60 s) holds only its far half (a scan taken while it pops up),
    so the newborn Kalman track starts with a jump toward us."""
    rng = random.Random(seed)
    e = Evader([], **dict(EVADER_PROFILES[profile], hide_seed=seed))
    pose = (*e.hide, e.hide_yaw)
    e.tick(Observation(50.2, pose))
    assert e.state == 'HIDE', e.state
    d, b = rng.uniform(2.5, 5.5), rng.uniform(-1.4, 1.4)
    hx, hy = pose[0] + d * math.cos(pose[2] + b), pose[1] + d * math.sin(pose[2] + b)
    me = SimpleNamespace(pose=pose)
    hunter = SimpleNamespace(active=False, pose=(hx, hy, rng.uniform(-math.pi, math.pi)), cfg=diff_car())
    tracker = ScanTracker(rng, MatchConfig(), CarConfig(), posts=[])
    hyaw = math.atan2(pose[1] - hy, pose[0] - hx)    # when it moves: straight at us
    t = 50.2
    while t < 66.:
        t = round(t + .05, 2)
        hunter.active = t >= 60.
        if t >= hunter_moves_at and hunter_speed:
            x, y, _ = hunter.pose
            hunter.pose = (x + hunter_speed * .05 * math.cos(hyaw), y + hunter_speed * .05 * math.sin(hyaw), hyaw)
        real = hunter.pose
        if partial and 60. <= t < 60.1:   # only the far 0.2 m of its 0.4 m length returns
            ux, uy = (hx - pose[0]) / d, (hy - pose[1]) / d
            hunter.pose = (hx + .1 * ux, hy + .1 * uy, math.atan2(uy, ux))
            hunter.cfg = SimpleNamespace(length=.2, width=.3)
        tracks = tracker.observe(t, me, hunter, [], [], False)
        hunter.pose, hunter.cfg = real, diff_car()
        off = drift * (t - 50.2)          # believed - true, along the line Hunter -> us
        ox, oy = off * (pose[0] - hx) / d, off * (pose[1] - hy) / d
        tracks = [Track(**dict(vars(k), x=k.x + ox, y=k.y + oy, vx=k.vx + drift * (pose[0] - hx) / d,
                               vy=k.vy + drift * (pose[1] - hy) / d)) for k in tracks]
        dec = e.tick(Observation(t, (pose[0] + ox, pose[1] + oy, pose[2]), tracks=tracks))
        if dec.state.startswith('FLEE'):
            return t, e.flee_reason, d
    return None, None, d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=300)
    a = ap.parse_args()
    for name, kw in (('plain', {}), ('newborn partial blob', dict(partial=True)),
                     ('odom drift 0.08 m/s', dict(drift=.08)), ('odom drift 0.15 m/s', dict(drift=.15))):
        early = [r for r in (one(s, **kw) for s in range(a.n)) if r[0] is not None and r[0] < 63.]
        print('still Hunter 60-63 s, %s: %d / %d seeds flee early' % (name, len(early), a.n))
        for t, why, d in early[:3]:
            print('  %.2f s  %.1f m  %s' % (t, d, why))
    late = [one(s, hunter_speed=.8) for s in range(min(a.n, 100))]
    flee = [r for r in late if r[0] is not None]
    print('Hunter drives at us at 0.8 m/s from 63 s: %d / %d flee, mean %.2f s after it starts'
          % (len(flee), len(late), sum(r[0] - 63. for r in flee) / max(1, len(flee))))


if __name__ == '__main__':
    main()
