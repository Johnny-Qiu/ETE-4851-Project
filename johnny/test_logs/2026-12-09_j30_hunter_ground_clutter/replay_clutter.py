"""Replay the J36 track recording (car still) through robot_perception ClutterFilter.

    python replay_clutter.py [name=value ...]      (ClutterFilter arguments)
Before 90 s nobody was in the field: every visible track is false. From 91.7 s a person walks in.
"""
import gzip
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'ros2_ws/src/robot_perception'))
from robot_perception.tracking import ClutterFilter  # noqa: E402

rows = [json.loads(line) for line in gzip.open(HERE / 'j36_tracks_car_still.jsonl.gz', 'rt')]
f = ClutterFilter(**{k: float(v) for k, v in (a.split('=') for a in sys.argv[1:])})
t0 = rows[0]['t']
out = []
for r in rows:
    vis = f.filter(r['msg']['stamp'], r['msg']['tracks'])
    out.append((r['t'] - t0, len(r['msg']['tracks']), [k for k in vis if not k['known_post']]))
for name, a, b in (('first 5 s', 0, 5), ('empty 5-90 s', 5, 90), ('person', 91.7, 1e9)):
    sel = [o for o in out if a <= o[0] < b]
    print(f"{name:13s} before {sum(o[1] for o in sel) / len(sel):5.1f} tracks/scan, after "
          f"{sum(len(o[2]) for o in sel) / len(sel):5.2f} (max {max(len(o[2]) for o in sel)}), "
          f"scans with any {100 * sum(bool(o[2]) for o in sel) / len(sel):5.1f} %, "
          f"ids {len({k['id'] for o in sel for k in o[2]})}")
# Tracks well inside the 10 m arc and away from the near clutter: the person. Share of them kept, per 5 s.
def person(k):
    d = math.hypot(k['x'], k['y'])
    return 3.6 < d < 9.2
raw = [(r['t'] - t0, [k for k in r['msg']['tracks'] if person(k)]) for r in rows]
for s in range(0, int(out[-1][0]) + 1, 5):
    n = sum(bool(k) for t, k in raw if s <= t < s + 5)
    m = sum(any(person(k) for k in o[2]) for o in out if s <= o[0] < s + 5)
    if n:
        rr = [math.hypot(k['x'], k['y']) for t, ks in raw if s <= t < s + 5 for k in ks]
        print(f'  {s:3d}-{s + 5:3d} s  scans with a track at 3.6-9.2 m: raw {n:2d}, kept {m:2d}   range {min(rr):.1f}-{max(rr):.1f} m')
