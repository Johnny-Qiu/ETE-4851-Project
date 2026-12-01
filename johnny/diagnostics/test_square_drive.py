"""SquarePlan on a kinematic car (min radius 0.4 m, yaw-rate limit from v/R). Run: python test_square_drive.py"""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from square_drive import SquarePlan  # noqa: E402


def drive(plan, dt=0.04, steer_bias=0.0, limit=4000):
    x = y = yaw = 0.0
    path = 0.0
    for _ in range(limit):
        v, wz, done = plan.step(x, y, yaw)
        if done:
            return x, y, yaw, path
        wz = max(-v / 0.4, min(v / 0.4, wz)) + steer_bias * v   # min radius + steering-play drift
        yaw += wz * dt
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        path += v * dt
    raise AssertionError('square never finished')


class Square(unittest.TestCase):
    def test_closes_on_start(self):
        x, y, yaw, path = drive(SquarePlan(side=2.0, radius=0.6, speed=0.4))
        self.assertLess(math.hypot(x, y), 0.1)
        self.assertAlmostEqual(path, 8 + 2 * math.pi * 0.6, delta=0.3)

    def test_closes_with_steering_drift(self):
        x, y, yaw, _ = drive(SquarePlan(side=2.0, radius=0.6, speed=0.4), steer_bias=math.radians(4))
        self.assertLess(math.hypot(x, y), 0.15)

    def test_turns_left_four_times(self):
        p = SquarePlan(side=1.0, radius=0.6, speed=0.4)
        drive(p)
        self.assertEqual(p.leg, 4)


if __name__ == '__main__':
    unittest.main()
