"""Heading hold for straight driving: counters steering play / drift (J5: 7-31 deg per 5 m, either way).

When the request is "straight" (|yaw rate| tiny) and the car is moving, the heading at that moment becomes the
target; a PI loop on the heading error adds a bounded steering correction.
A turn or invalid heading resets hold. The race can retain its heading target
through a commanded stop, with zero correction and cleared integral at rest.
"""
import math


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class HeadingHold:
    def __init__(self, kp=2.5, ki=1.5, max_correction_rad=math.radians(5.0), straight_wz=0.02,
                 min_speed=0.15, integral_limit=0.4, *, reverse_kp=1.25, reverse_ki=0.55,
                 reverse_integral_limit=0.75, keep_target_on_stop=False):
        self.kp, self.ki = kp, ki
        self.max_delta = max_correction_rad
        self.straight_wz, self.min_speed = straight_wz, min_speed
        self.integral_limit = integral_limit
        self.reverse_kp, self.reverse_ki = reverse_kp, reverse_ki
        self.reverse_integral_limit = reverse_integral_limit
        self.keep_target_on_stop = keep_target_on_stop
        self.reset()

    def reset(self):
        self.target = None
        self.integral = 0.0
        self.direction = 0

    def correction(self, v_cmd, wz_cmd, yaw, dt, model):
        """Returns an axle-angle correction (rad, + left) to add to the feed-forward steering; 0 when idle.
        yaw: measured heading (rad, CCW +), None if unavailable."""
        if yaw is None or not math.isfinite(yaw) or abs(wz_cmd) > self.straight_wz:
            self.reset()
            return 0.0
        if abs(v_cmd) < self.min_speed:
            if self.keep_target_on_stop:
                self.integral = 0.0
                self.direction = 0
            else:
                self.reset()
            return 0.0
        direction = 1 if v_cmd > 0 else -1
        if direction != self.direction:
            self.integral = 0.0
            self.direction = direction
        if self.target is None:
            self.target = yaw
        err = angle_diff(self.target, yaw)
        if direction < 0:
            kp, ki, limit = self.reverse_kp, self.reverse_ki, self.reverse_integral_limit
        else:
            kp, ki, limit = self.kp, self.ki, self.integral_limit
        self.integral = max(-limit, min(limit, self.integral + err * dt))
        wz = kp * err + ki * self.integral
        delta = math.atan(wz * model.wheelbase / (model.axle_factor * v_cmd))
        return max(-self.max_delta, min(self.max_delta, delta))
