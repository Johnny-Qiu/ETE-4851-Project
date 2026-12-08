"""SquarePlan on a kinematic car (min radius 0.4 m, yaw-rate limit from v/R). Run: python test_square_drive.py"""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from square_drive import SquarePlan, StallBoost  # noqa: E402


def drive(plan, dt=0.04, steer_bias=0.0, limit=4000, lag_s=0.0, trace=None):
    x = y = yaw = 0.0
    path = 0.0
    queue = [0.0] * int(round(lag_s / dt))   # curvature commands still on their way to the wheels
    for _ in range(limit):
        v, wz, done = plan.step(x, y, yaw)
        if done:
            return x, y, yaw, path
        queue.append(wz / v if v else 0.0)
        k = queue.pop(0)
        wz = max(-v / 0.4, min(v / 0.4, k * v)) + steer_bias * v   # min radius + steering-play drift
        if trace is not None:
            trace.append((plan.leg, plan.phase, yaw))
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

    def test_grass_tuning_still_closes(self):
        # Faster corners + early corner exit (steering lag) must still close the square.
        # This model has no steering lag, so the early exit cuts each corner slightly: path ~0.5 m shorter.
        x, y, yaw, path = drive(SquarePlan(side=2.0, radius=0.6, speed=0.72, arc_speed=1.0, arc_lead_s=0.15))
        self.assertLess(math.hypot(x, y), 0.15)
        self.assertAlmostEqual(path, 8 + 2 * math.pi * 0.6, delta=0.7)

    def test_lead_cancels_measured_steering_lag(self):
        # grass_3: the car kept turning ~0.36 s after each corner ended -> 15-20 deg overshoot, then wiggle.
        def worst_overshoot(lead, k_heading):
            trace = []
            drive(SquarePlan(side=2.0, radius=0.6, speed=0.72, arc_speed=1.0, arc_lead_s=lead, k_heading=k_heading),
                  lag_s=0.36,
                  trace=trace)
            worst = 0.0
            for leg in (1, 2, 3):
                target = math.radians(90 * leg)
                errs = [math.atan2(math.sin(yw - target), math.cos(yw - target))
                        for lg, ph, yw in trace if lg == leg and ph == 'straight']
                worst = max(worst, max(errs))
            return math.degrees(worst)
        self.assertGreater(worst_overshoot(0.15, 1.5), 10)   # what grass_3 did (real: 15-20 deg)
        self.assertLess(worst_overshoot(0.35, 1.0), 6)

    def test_closes_with_lag_and_lead(self):
        x, y, yaw, _ = drive(SquarePlan(side=2.0, radius=0.6, speed=0.72, arc_speed=1.0, arc_lead_s=0.35,
                                        k_heading=1.0), lag_s=0.36)
        self.assertLess(math.hypot(x, y), 0.25)

    def test_aborts_when_imu_yaw_sign_is_flipped(self):
        # grass_6_fw10: the IMU reported left turns as right; the plan oscillated around -90 deg and drove 11 m.
        p = SquarePlan(side=2.0, radius=0.6, speed=0.72, arc_speed=1.0, arc_lead_s=0.35, k_heading=1.0)
        x = y = yaw = 0.0
        dt = 0.04
        done = False
        for _ in range(2000):
            v, wz, done = p.step(x, y, -yaw)          # sensor sign flipped
            if done:
                break
            yaw += max(-v / 0.4, min(v / 0.4, wz)) * dt
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
        self.assertTrue(done)
        self.assertIsNotNone(p.abort)
        self.assertLess(math.hypot(x, y), 4.0)

    def test_no_abort_on_normal_square(self):
        p = SquarePlan(side=2.0, radius=0.6, speed=0.72, arc_speed=1.0, arc_lead_s=0.35, k_heading=1.0)
        drive(p, lag_s=0.36)
        self.assertIsNone(p.abort)
        self.assertEqual(p.leg, 4)

    def test_arc_uses_arc_speed_same_radius(self):
        p = SquarePlan(side=0.0, radius=0.6, speed=0.72, arc_speed=1.0)
        p.step(0, 0, 0)
        v, wz, _ = p.step(0.01, 0, 0)
        self.assertEqual(p.phase, 'arc')
        self.assertAlmostEqual(v, 1.0)
        self.assertAlmostEqual(v / wz, 0.6)


class Boost(unittest.TestCase):
    def test_no_boost_while_moving(self):
        b = StallBoost()
        for i in range(100):
            t = i * 0.04
            self.assertAlmostEqual(b.update(t, 0.7 * t, 0.0, 0.7), 0.7)

    def test_boosts_when_stalled_then_decays(self):
        b = StallBoost(step=0.15, every_s=0.4, max_speed=1.3)
        for i in range(100):           # 4 s stuck in place
            out = b.update(i * 0.04, 1.0, 1.0, 1.0)
        self.assertAlmostEqual(out, 1.3)  # capped
        x = 1.0
        for i in range(100, 150):      # breaks free: 2 s moving at 1 m/s
            x += 0.04
            out = b.update(i * 0.04, x, 1.0, 1.0)
        self.assertAlmostEqual(out, 1.0)

    def test_no_boost_at_startup(self):
        b = StallBoost()
        for i in range(15):            # first 0.6 s: throttle ramp, car not moving yet
            self.assertAlmostEqual(b.update(i * 0.04, 0, 0, 0.72), 0.72)

    def test_resets_on_stop(self):
        b = StallBoost()
        for i in range(60):
            b.update(i * 0.04, 0, 0, 1.0)
        self.assertGreater(b.boost, 0)
        self.assertEqual(b.update(3.0, 0, 0, 0.0), 0.0)
        self.assertEqual(b.boost, 0.0)


if __name__ == '__main__':
    unittest.main()
