"""Heading hold for straight driving: counters steering play / drift (J5: 7-31 deg per 5 m, either way).

When the request is "straight" (|yaw rate| tiny) and the car is moving, the heading at that moment becomes the
target; a PI loop on the heading error adds a small yaw-rate correction, which the drive model turns into a
small steering angle. The correction is limited so it can never become a real turn. Any real turn request
releases the hold and the next straight segment takes a new target. Pure Python.

Gains are provisional until J6 (steering speed) is measured; the test plant in test/test_core.py uses an
assumed 0.15 s servo lag. kp 2.5 / ki 1.5 chosen offline: drift of 0.9 deg axle bias -> <1 deg after 5 m;
still settles (few overshoots) if the steering lag is 0.5 s. Revisit after J6.
"""
import math


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class HeadingHold:
    def __init__(self, kp=2.5, ki=1.5, max_correction_rad=math.radians(5.0), straight_wz=0.02,
                 min_speed=0.15, integral_limit=0.4):
        self.kp, self.ki = kp, ki
        self.max_delta = max_correction_rad
        self.straight_wz, self.min_speed = straight_wz, min_speed
        self.integral_limit = integral_limit
        self.target = None
        self.integral = 0.0

    def reset(self):
        self.target = None
        self.integral = 0.0

    def correction(self, v_cmd, wz_cmd, yaw, dt, model):
        """Returns an axle-angle correction (rad, + left) to add to the feed-forward steering; 0 when idle.
        yaw: measured heading (rad, CCW +), None if unavailable."""
        if yaw is None or abs(wz_cmd) > self.straight_wz or abs(v_cmd) < self.min_speed:
            self.reset()
            return 0.0
        if self.target is None:
            self.target = yaw
            self.integral = 0.0
        err = angle_diff(self.target, yaw)
        self.integral = max(-self.integral_limit, min(self.integral_limit, self.integral + err * dt))
        wz = self.kp * err + self.ki * self.integral
        delta = math.atan(wz * model.wheelbase / (model.axle_factor * v_cmd))
        return max(-self.max_delta, min(self.max_delta, delta))
