"""Re-review of the crab dodge fixes (bbdbe60).   python rereview.py
A: a rival that stops (or keeps going) while we pass it. B: how often a real-looking moving robot counts as predictable.
C: the J36 walk-in (a person, real tracker output). A uses the car's SafetyReflex (grass, creep 0.10)
on the rival's outline, 0.1 s old at 10 Hz; no posts or blocks."""
import gzip, json, math, random, sys
from pathlib import Path
R = Path(__file__).resolve().parents[3]
for p in ('robot_navigation', 'robot_perception', 'robot_hardware'):
    sys.path.insert(0, str(R / 'ros2_ws/src' / p))
from robot_navigation.event_common import corners, exterior_gap  # noqa: E402
from robot_hardware.safety import SafetyReflex  # noqa: E402
from robot_navigation.pass_planner import CrabDodge  # noqa: E402


def track(t, x, y, vx, vy, moving):
    return dict(id='r', x=x, y=y, vx=vx, vy=vy, yaw=math.atan2(vy, vx) if vx or vy else 0., length=.34, width=.28, seen=t,
                moving_for=moving, known_post=False, grey_block=False)


def follow(u, stop_gap):
    """We do 1 m/s, the rival u (negative = oncoming) on our line; it stops for good once stop_gap m ahead of us (None = never)."""
    d = CrabDodge([], [])
    reflex, pts, stop_now, v_now = SafetyReflex(dict(x=0., y=0., yaw=0., roll=0.), 'grass', creep_mps=.1), [], False, 1.
    x = y = t = 0.
    rx, stopped, used, states, gap, at, v_at = (3.5 if u > 0 else 8.), None, 0, [], 9., None, None
    while t < 14 and x < 14:
        if stopped is None and stop_gap is not None and rx - x < stop_gap:
            stopped = t
        v = 0. if stopped is not None else u
        rx += v * .05
        moving = 0. if v == 0 else 5.
        if round(t / .05) % 2 == 0:
            reflex.points, reflex.scan_time = pts, t
            reflex.clear_distance = reflex.clear_along(reflex.beta)
            c = corners((rx, 0., 0.), .341, .28)
            pts = [(a[0] + (b[0] - a[0]) * i / 10 - x, a[1] + (b[1] - a[1]) * i / 10 - y) for a, b in zip(c, c[1:] + c[:1]) for i in range(10)]
            pts = [q for q in pts if abs(math.atan2(q[1], q[0])) < math.radians(125)]
            d.update_tracks(t, [track(t, rx, 0., v, 0., moving)])
        o = d.command(t, 60 + t, (x, y, 0.), v_now, (18., 0., 0.), 1., 0., stop_now, math.radians(15.84))
        vy = o[2] if o else 0.
        used += o is not None
        if not states or states[-1] != d.pp.state:
            states.append(d.pp.state)
        want = o[0] if o else 1.
        lim = reflex.speed_limit(t, math.hypot(want, vy), math.atan2(vy, want))
        k = min(1., lim / math.hypot(want, vy))
        stop_now = lim < .05
        target = want * k if want * k >= .05 else 0.
        v_now += max(-.15, min(.1, target - v_now))                # brakes at 3 m/s^2, pulls away at 2
        x += v_now * .05
        y += (vy / want) * v_now * .05
        g = exterior_gap(corners((x, y, 0.), .341, .28), corners((rx, 0., 0.), .341, .28))
        if g < gap:
            gap, at, v_at = g, round(t, 1), v_now
        t += .05
    return states, used, gap, at, y, v_at


def predictable(u, sigma, n=300):
    """Share of 10 Hz updates (after 1.5 s) with the rival accepted; sigma = white position noise of the track, m."""
    ok = tot = 0
    for s in range(n // 30):
        rng, d = random.Random(s), CrabDodge([], [])
        for i in range(45):
            t = i * .1
            d.update_tracks(t, [track(t, 4 + u * t * 0 + rng.gauss(0, sigma), -2 + u * t + rng.gauss(0, sigma), 0., u, t)])
            if t > 1.5:
                tot += 1
                ok += bool(d.rivals(t, (0., 0., 0.)))
    return ok / tot


print('A. passing a robot on our line (gap <= 0 = contact)')
for u in (.4, -.6):
    for stop in (None, 3., 2.5, 2., 1.5, 1., .7, .4, .1):
        s, n, g, at, _, va = follow(u, stop)
        print(f'  rival {u:+.1f} m/s, stops at {stop!s:4} m ahead: {" > ".join(s):40s} dodge steps {n:3d}  closest gap {g:+.2f} m at {at} s, our speed then {va:.1f}')
print('B. share of updates where a straight-driving robot is accepted as predictable')
for sigma in (0., .005, .01, .02, .03, .05):
    print(f'  position noise {100 * sigma:3.1f} cm: ' + '  '.join(f'{u} m/s {100 * predictable(u, sigma):3.0f} %' for u in (.3, .5, .8)))
rows = [json.loads(l) for l in gzip.open(R / 'johnny/test_logs/2026-12-09_j30_hunter_ground_clutter/j36_tracks_car_still.jsonl.gz', 'rt')]
t0 = rows[0]['t']
for filt in (True, False):
    d, seen, ok, mv = CrabDodge([], [], clutter_filter=filt, track_range_m=9.2), 0, 0, 0
    for r in rows:
        t = r['t'] - t0
        d.update_tracks(t, r['msg']['tracks'], r['msg']['stamp'])
        if t < 91.7:
            continue
        person = [k for k in r['msg']['tracks'] if 3.6 < math.hypot(k['x'], k['y']) < 9.2 and math.hypot(k['vx'], k['vy']) > .3]
        seen += bool(person)
        mv += any(k['moving_for'] >= 1 for k in person)
        ok += bool(person) and any(math.hypot(q['x'], q['y']) > 3.6 for q in d.rivals(t, (0., 0., 0.)))
    print(f'C. J36 person walking, clutter filter {filt}: {seen} scans with a moving track at 3.6-9.2 m, moving_for >= 1 s in {mv}, accepted as a rival in {ok}')
