"""Rear-camera reverse guard A/B (TRADER_REAR_HOLD_S, Johnny 2026-12-10 04:40) in trader2d realcar `fri` (+ wait_clear 3.0).

Rear camera model: at the rear bumper facing back, 72 deg, 4 m, a frame every 0.5 s, 20 % of frames miss (= "clear");
range = gap from the bumper to the robot box. Scenarios:
  cross   a robot stops 0.15 m behind our bumper when we start the beep at our FIRST post and leaves 4.0 s later
          (traffic off): today's undock (0.235 m at 0.08 m/s) backs into it
  never   the same robot never leaves (traffic off): the guard must not leave us stuck
  traffic the two scripted traders, no extra robot (do-no-harm), seeds 0-39 + 100-139
Arms: off (hold 0 = today's car) / on (hold 10 s, then creep only above 0.15 m; v1 = 3 s cap, results_v1). usage: bench.py <out.json> [workers]
LiDAR tracks are masked to the car's front 180 deg (sensors.lua: cos(bearing) >= 0): trader2d's oracle tracks are 360 deg,
which let the undock YIELD see the robot behind (not the car's case).
"""
import json, math, multiprocessing as mp, random, sys
from dataclasses import replace
from pathlib import Path
HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / 'simulation' / 'trader2d'))
import realcar, trader2d  # noqa: E402
from robot_navigation.event_common import corners, exterior_gap  # noqa: E402

FRI = replace(realcar.MODES['fri'], trader={**realcar.MODES['fri'].trader, 'wait_clear_m': 3.})
HFOV, RANGE, PERIOD, MISS, GAP = math.radians(72), 4.0, .5, .2, .15
L, W = trader2d.SIZE


def rear_point(pose):
    x, y, yaw = pose
    return x - math.cos(yaw) * L / 2, y - math.sin(yaw) * L / 2


def rear_gap(pose, others):
    """Nearest robot box behind us inside the rear camera's cone, bumper to box (inf if none)."""
    x, y, yaw = pose
    rx, ry = rear_point(pose)
    best = math.inf
    for o in others:
        b = math.atan2(o[1] - ry, o[0] - rx) - (yaw + math.pi)
        if abs(math.atan2(math.sin(b), math.cos(b))) > HFOV / 2:
            continue
        g = exterior_gap(corners((rx, ry, yaw), .02, W), corners(o[:3], o[3], o[4]))
        if g <= RANGE:
            best = min(best, g)
    return best


def one(args):
    seed, scenario, arm = args
    run = realcar.RealCarRun(trader2d.TraderConfig(seed=seed, blocks='proposal', traffic=scenario == 'traffic'), FRI)
    run.core.rear_hold_s = 10. if arm == 'on' else 0.   # planner 09:00: hold 10 s, then creep only while gap > 0.15 m
    rng = random.Random(f'rear/{seed}/{scenario}')
    cam = dict(next_t=0., value=None)
    extra = dict(id='parked', length_m=.45, width_m=.30, keyframes=None)
    tick = run.core.tick

    def wrapped(o):
        if run.t >= cam['next_t']:                       # a new detector frame
            cam['next_t'] = run.t + PERIOD
            cam['value'] = math.inf if rng.random() < MISS else rear_gap(run.car.pose, run.others)
        x, y, yaw = run.car.pose
        front = [t for t in o.tracks if math.cos(math.atan2(t.y - y, t.x - x) - yaw) >= 0]   # front-only LiDAR
        d = tick(replace(o, tracks=front, rear_robot_m=None if cam['value'] is None else min(cam['value'], 99.)))
        if scenario in ('cross', 'never') and extra['keyframes'] is None and d.state == 'BEEP':
            x, y, yaw = run.car.pose
            rx, ry = rear_point(run.car.pose)
            cx, cy = rx - math.cos(yaw) * (GAP + extra['width_m'] / 2), ry - math.sin(yaw) * (GAP + extra['width_m'] / 2)
            end = run.t + (4.0 if scenario == 'cross' else 10_000.)
            extra['keyframes'] = [(run.t, cx, cy, yaw + math.pi / 2), (end, cx, cy, yaw + math.pi / 2)]
            run.traders.append(extra)
        return d
    run.core.tick = wrapped
    s = run.run()
    own = {k: v for k, v in (s.get('contacts') or {}).items()}
    return dict(seed=seed, scenario=scenario, arm=arm, result=s['result'], trades=s['trades'], passed=s['passed'],
                exited=s.get('exited'), time_s=s['time_s'], contact_steps=s['contact_steps'], struck_steps=s.get('struck_steps'),
                routed_contact_steps=s.get('routed_contact_steps'), parked_contact='parked (own)' in own or 'parked' in own,
                parked_contact_state=(own.get('parked (own)') or own.get('parked') or [None, None])[1], rear_holds=run.core.rear_holds,
                rear_hold_timeouts=run.core.rear_hold_timeouts)


if __name__ == '__main__':
    out = sys.argv[1]
    workers = int(sys.argv[2]) if len(sys.argv) > 2 else 4
    jobs = [(s, sc, a) for sc in ('cross', 'never') for s in range(20) for a in ('off', 'on')]
    jobs += [(s, 'traffic', a) for s in list(range(40)) + list(range(100, 140)) for a in ('off', 'on')]
    rows = []
    with mp.Pool(workers) as p, Path(out + 'l').open('w') as f:
        for r in p.imap_unordered(one, jobs, chunksize=1):
            rows.append(r); f.write(json.dumps(r) + '\n'); f.flush()
    Path(out).write_text(json.dumps(rows, indent=1))
