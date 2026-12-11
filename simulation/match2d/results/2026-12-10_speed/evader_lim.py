"""hybrid_bench.py with OUR Evader's LiDAR limited to 5 m dead ahead / 8 m at the sides (car finding 2026-12-11).
Same args as hybrid_bench.py:  python evader_lim.py --seeds 60 ... (run from the repo root, match2d on sys.path)."""
import math, sys
from pathlib import Path
M2D = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(M2D))
import match2d  # noqa: E402

LIM = True


def limit_m(rel):
    rel = abs(math.degrees(rel))
    return 5. if rel <= 15. else 8. if rel >= 60. else 5. + 3. * (rel - 15.) / 45.


_scan = match2d.ScanTracker.scan


def scan(self, pose, objects):
    out = _scan(self, pose, objects)
    if self.car is not self.cfg.evader:
        return out
    o = self.sensor(pose)
    return [p for p in out if p[3] != 'car' or p[2] <= limit_m(match2d.wrap(math.atan2(p[1] - o[1], p[0] - o[0]) - pose[2]))]


match2d.ScanTracker.scan = scan
import hybrid_bench  # noqa: E402
if __name__ == '__main__':
    hybrid_bench.main()
