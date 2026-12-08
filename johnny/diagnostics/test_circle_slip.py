"""circle_slip.summarize on made-up samples. Run: python test_circle_slip.py"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from circle_slip import YawRate, summarize  # noqa: E402
import math  # noqa: E402


class Summarize(unittest.TestCase):
    def test_no_slide(self):
        s = [(i * .04, 1.0, 1.0 / .45) for i in range(100)]
        r = summarize(s, .45)
        self.assertAlmostEqual(r['grip'], 1.0, places=3)
        self.assertAlmostEqual(r['real_radius_m'], .45, places=3)

    def test_slide_and_right_turn(self):
        s = [(i * .04, 1.2, -0.8 * 1.2 / .45) for i in range(100)]
        r = summarize(s, .45)
        self.assertAlmostEqual(r['grip'], .8, places=3)
        self.assertAlmostEqual(r['real_radius_m'], .45 / .8, places=3)

    def test_settle_excluded_and_short(self):
        s = [(0., 0., 0.)] * 5 + [(2. + i * .04, 1.0, 2.0) for i in range(20)]
        self.assertEqual(summarize(s, .5)['grip'], 1.0)
        self.assertIsNone(summarize(s[:8], .5))


class Rate(unittest.TestCase):
    def test_rate_from_orientation_across_wrap(self):
        r = YawRate()
        out = None
        for i in range(200):            # 2.2 rad/s left for 8 s: crosses +-pi several times
            t = i * 0.04
            yaw = 2.2 * t
            out = r.update(t, math.sin(yaw / 2), math.cos(yaw / 2))
        self.assertAlmostEqual(out, 2.2, places=6)

    def test_right_turn_and_gap(self):
        r = YawRate()
        r.update(0.0, 0.0, 1.0)
        yaw = -0.1
        self.assertAlmostEqual(r.update(0.04, math.sin(yaw / 2), math.cos(yaw / 2)), -2.5, places=6)
        self.assertIsNone(r.update(2.0, 0.0, 1.0))   # telemetry gap: no rate until the next sample


if __name__ == '__main__':
    unittest.main()
