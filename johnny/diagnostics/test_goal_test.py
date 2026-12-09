"""goal_test.run_stats on fake pose streams (no ROS). Run: python test_goal_test.py"""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from goal_test import run_stats  # noqa: E402


def stream(start, heading, length, offset=lambda s: 0.0, v=1.0, n=50):
    """Samples along a line from start on heading, displaced sideways (left +) by offset(s)."""
    c, s_ = math.cos(heading), math.sin(heading)
    out = []
    for i in range(n + 1):
        d = length * i / n
        o = offset(d)
        out.append((start[0] + d * c - o * s_, start[1] + d * s_ + o * c, v))
    return out


class RunStats(unittest.TestCase):
    def test_straight_line_exact_stop(self):
        st = run_stats((0, 0), (3, 0), stream((0, 0), 0, 3), (3, 0))
        self.assertAlmostEqual(st['weave_m'], 0, places=9)
        self.assertAlmostEqual(st['weave_pp_m'], 0, places=9)
        self.assertAlmostEqual(st['past_m'], 0, places=9)
        self.assertAlmostEqual(st['peak_v'], 1.0)

    def test_weave_rotated_frame(self):
        h = math.radians(30)   # the start->goal line is not the x axis
        start, L = (1.0, -2.0), 5.0
        goal = (start[0] + L * math.cos(h), start[1] + L * math.sin(h))
        tr = stream(start, h, L, offset=lambda d: 0.15 * math.sin(2 * math.pi * d / 2.0) - 0.05, n=200)
        st = run_stats(start, goal, tr, goal)
        self.assertAlmostEqual(st['weave_m'], 0.20, places=3)    # -0.05 - 0.15
        self.assertAlmostEqual(st['weave_pp_m'], 0.30, places=3)

    def test_overshoot_and_short(self):
        tr = stream((0, 0), 0, 3)
        self.assertAlmostEqual(run_stats((0, 0), (3, 0), tr, (3.4, 0.1))['past_m'], 0.4)
        self.assertAlmostEqual(run_stats((0, 0), (3, 0), tr, (2.7, -0.2))['past_m'], -0.3)
        # backwards goal (-y): overshoot is measured along start->goal, not along +x
        self.assertAlmostEqual(run_stats((0, 0), (0, -2), stream((0, 0), -math.pi / 2, 2), (0.05, -2.25))['past_m'],
                               0.25)

    def test_peak_speed_uses_abs_and_skips_missing(self):
        tr = [(0, 0, None), (0.5, 0, 0.8), (1.0, 0, -1.6), (1.5, 0, 1.2), (2, 0, None)]
        self.assertAlmostEqual(run_stats((0, 0), (2, 0), tr, (2, 0))['peak_v'], 1.6)

    def test_no_speeds(self):
        st = run_stats((0, 0), (2, 0), [(1, 0.1, None), (2, 0, None)], (2, 0))
        self.assertIsNone(st['peak_v'])
        self.assertAlmostEqual(st['weave_m'], 0.1)

    def test_start_equals_goal(self):   # turn on the spot: no line, nothing to project on
        st = run_stats((1, 1), (1, 1), [(1, 1, 0.3)], (1.1, 1))
        self.assertIsNone(st['weave_m'])
        self.assertIsNone(st['past_m'])
        self.assertAlmostEqual(st['peak_v'], 0.3)

    def test_empty_track(self):   # goal rejected / no pose while driving
        st = run_stats((0, 0), (3, 0), [], (0.2, 0))
        self.assertIsNone(st['weave_m'])
        self.assertIsNone(st['peak_v'])
        self.assertAlmostEqual(st['past_m'], -2.8)


if __name__ == '__main__':
    unittest.main()
