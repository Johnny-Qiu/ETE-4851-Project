"""Friday-line regression with the CAR's occupancy rule: game_core skips tracks flagged known_post, and
tracking.Tracker flags every track within 0.5*hypot(w,d)+0.3 (~0.754 m) of a post centre. So occupied_posts only
contains posts with a robot farther than that from the centre (never, for a robot within 0.45 m of the opening).
    python bench_kp.py <repo> --workers 4 [--arms parked,two,one]"""
import sys, math, json, multiprocessing as mp, os
from pathlib import Path
REPO = Path(sys.argv[1]).resolve()
os.environ['SRC'] = str(REPO)
sys.path.insert(0, str(REPO / 'johnny/event4/test_logs/2026-12-10_friday_line_regression'))
import bench  # noqa
from trader2d import POSTS  # noqa
from robot_navigation import trader  # noqa
R = {p['id']: 0.5 * math.hypot(p.get('width_m', .8), p.get('depth_m', .4)) + 0.3 for p in POSTS}
_tick = trader.TradingPost.tick
def tick(self, o):
    if o.occupied_posts:
        keep = set()
        for p in POSTS:
            if p['id'] not in o.occupied_posts: continue
            cx, cy = p['center'][:2]; ox, oy = p['opening'][:2]
            if any(math.hypot(t.x - ox, t.y - oy) < .45 and math.hypot(t.x - cx, t.y - cy) > R[p['id']] for t in o.tracks):
                keep.add(p['id'])
        o.occupied_posts = keep
    return _tick(self, o)
if os.environ.get('KP', '1') == '1':
    trader.TradingPost.tick = tick
if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser(); ap.add_argument('repo'); ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--arms', default='parked,two,one'); ap.add_argument('--out', default='results_kp.json')
    a = ap.parse_args()
    with mp.Pool(a.workers) as pool:
        rows = pool.map(bench.job, bench.jobs(a.arms.split(',')), chunksize=1)
    Path(a.out).write_text(json.dumps(rows, default=list, indent=1))
    print('\n'.join(bench.report(rows)) if isinstance(bench.report(rows), list) else bench.report(rows))
