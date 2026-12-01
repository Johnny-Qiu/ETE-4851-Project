import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ekf_square import summarize  # noqa: E402


def square(side=2.0, n=50, drift=0.0):
    pts, yaw = [], 0.0
    x = y = 0.0
    for leg in range(4):
        for _ in range(n):
            x += side / n * math.cos(yaw)
            y += side / n * math.sin(yaw)
            pts.append((x, y, yaw))
        yaw += math.pi / 2 + drift
    return [(0.0, 0.0, 0.0)] + pts


class Square(unittest.TestCase):
    def test_perfect_square_closes(self):
        r = summarize(square(), square(), [p[2] for p in square()])
        self.assertAlmostEqual(r['path_m'], 8.0, places=3)
        self.assertLess(r['ekf_end_error_m'], 1e-9)
        self.assertAlmostEqual(r['ekf_turn_deg'], 270.0, places=1)  # 3 corners driven before the last leg ends

    def test_heading_drift_opens_the_square(self):
        r = summarize(square(drift=math.radians(5)), square(), [])
        self.assertGreater(r['ekf_end_error_m'], 0.2)
        self.assertGreater(r['ekf_end_error_pct'], 2)


if __name__ == '__main__':
    unittest.main()
