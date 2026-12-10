"""Fault 2 after the fix (desktop, 2026-12-10): J36 grass clutter (car still, empty field, 5-90 s) replayed CONTINUOUSLY
through one CrabDodge per goal bearing (track history + CTRV fit kept across scans, as on the car), driving at 1 m/s,
120 s into the heat. Counts scans where a dodge would start from IDLE. Arms: as shipped (clutter filter + CTRV gate),
CTRV gate only (no clutter filter), and neither (only moving_for / speed) for reference."""
import copy, sys, gzip, json, math, pathlib
R = pathlib.Path(sys.argv[1])
for p in ('robot_navigation', 'robot_perception'):
    sys.path.insert(0, str(R / 'ros2_ws/src' / p))
from robot_navigation import pass_planner as pp_mod
from robot_navigation.pass_planner import CrabDodge
rows = [json.loads(l) for l in gzip.open(R / 'johnny/test_logs/2026-12-09_j30_hunter_ground_clutter/j36_tracks_car_still.jsonl.gz', 'rt')]
t0 = rows[0]['t']; rows = [r for r in rows if 5 <= r['t'] - t0 < 90]
arms = {'shipped (clutter filter + CTRV gate)': {}, 'CTRV gate only': dict(clutter_filter=False),
        'moving_for/speed only': dict(clutter_filter=False, max_fit_rms_m=1e9, max_wz=1e9, min_fit_s=0.),
        'no filter (as 247aa6e)': dict(clutter_filter=False, max_fit_rms_m=1e9, max_wz=1e9, min_fit_s=0., min_moving_s=0., min_speed_mps=0.)}
for name, kw in arms.items():
    tot = 0
    for b in (-30, -20, -10, 0, 10, 20, 30):
        d = CrabDodge([], [], **kw); a = math.radians(b); goal = (9 * math.cos(a), 9 * math.sin(a), a); starts = 0
        if 'only' in name and 'CTRV' not in name or '247aa6e' in name:
            d.fits = None
        for r in rows:
            t = r['t'] - t0
            if 'only' in name and 'CTRV' not in name or '247aa6e' in name:
                d.tracks, d.tracks_t = r['msg']['tracks'], t
                d.fits = {k['id']: (math.hypot(k['vx'], k['vy']), math.atan2(k['vy'], k['vx']), 0., 0.) for k in d.tracks}
            else:
                d.update_tracks(t, r['msg']['tracks'], r['msg']['stamp'])
            q = copy.copy(d); q.pp = pp_mod.PassPlanner(copy.copy(d.pp.cfg)); q.last_t = None
            starts += q.command(t, 120., (0., 0., a), 1.0, goal, 1.0, 0., False) is not None
        tot += starts
        print(f'{name:38s} goal {b:+3d} deg: dodge would start in {100 * starts / len(rows):5.1f} % of {len(rows)} scans')
    print(f'{name:38s} TOTAL {tot}\n')
