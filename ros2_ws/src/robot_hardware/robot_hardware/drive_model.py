"""Measured drive model: /cmd_vel (m/s, rad/s) <-> throttle fraction and steering. Pure Python, no ROS.

Numbers come from johnny/config/robot_geometry.json (J1, J5) and drive_setup.json. Conventions:
- throttle: fraction -1..1 of full duty, + = forward (before the per-motor signs in the protocol).
- steering: dashboard units -1..1 (+1 = what the D key sends). ROS left turn (+angular.z) maps through
  steer_left_sign. Wheel angle is assumed linear in servo pulse up to full lock (not measured per knuckle).
- delta: equivalent opposite-phase axle angle, rad, + = left. Yaw rate = 2 v tan(delta) / wheelbase.
- steer mode (INTERFACES.md /drive/steer_mode): '4ws' (default) = both axles, opposite phase; 'front' / 'rear' =
  that axle only, the other held centred -> yaw rate = v tan(delta) / wheelbase (half), min radius doubles.
  The turn direction for a given steering value is the same in every mode (the rear servo already points the
  rear wheels opposite to the front), forward and reverse.
"""
import math

AXLE_FACTOR = {'4ws': 2, 'front': 1, 'rear': 1}


def interp(table, x):
    """Piecewise-linear lookup in a list of (x, y) pairs sorted by x; clamps at both ends."""
    if x <= table[0][0]:
        return table[0][1]
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return table[-1][1]


class DriveModel:
    def __init__(self, geometry, setup, surface='pavement'):
        cal = geometry['drive_calibration']
        if surface not in ('pavement', 'grass'):
            raise ValueError('surface must be pavement or grass')
        self.surface = surface
        self.table = [tuple(p) for p in cal[surface]['throttle_speed_mps']]  # (throttle, m/s)
        if any(b[0] <= a[0] or b[1] <= a[1] for a, b in zip(self.table, self.table[1:])):
            raise ValueError('throttle/speed table must be strictly increasing')
        self.inverse = [(v, t) for t, v in self.table]
        self.top_speed = self.table[-1][1]
        self.wheelbase = float(geometry['wheelbase_m'])
        lock = geometry.get('steering_lock_angle_deg')
        if lock is None:
            raise ValueError('steering_lock_angle_deg is not measured (null)')
        self.lock = math.radians(float(lock))
        self.min_radius = self.wheelbase / (2 * math.tan(self.lock))
        self.steer_left_sign = int(setup['steer_left_sign'])
        self.min_throttle = float(setup['min_moving_throttle'])
        self.ramp_s = float(setup['throttle_ramp_s'])
        self.min_speed = 0.05  # m/s; below this a command means stop
        self.mode = '4ws'

    # --- speed ---------------------------------------------------------------------------------
    def throttle_for(self, v):
        """Feed-forward throttle fraction for a signed speed request (m/s). Same model in reverse (J5)."""
        if not math.isfinite(v) or abs(v) < self.min_speed:
            return 0.0
        t = interp(self.inverse, min(abs(v), self.top_speed))
        return math.copysign(max(t, self.min_throttle), v)

    def speed_for(self, throttle):
        return math.copysign(interp(self.table, min(abs(throttle), 1.0)), throttle)

    def ramp(self, previous, target, dt):
        """Rising |throttle| is rate limited (0 -> 1 in ramp_s); falling or stopping is immediate.
        A sign change drops to 0 first (the MCU also holds 0 for 500 ms before reversing)."""
        if target == 0:
            return 0.0
        if previous != 0 and math.copysign(1, previous) != math.copysign(1, target):
            return 0.0
        if abs(target) <= abs(previous) or self.ramp_s <= 0:
            return target
        step = dt / self.ramp_s
        return math.copysign(min(abs(target), abs(previous) + step), target)

    # --- steering ------------------------------------------------------------------------------
    def delta_for(self, v, wz, previous_delta=0.0):
        """Axle angle for (v, yaw rate). Clamped to the measured lock. Near standstill the car cannot
        turn, so keep the previous angle (no servo chatter) unless wz is zero."""
        if not math.isfinite(v) or not math.isfinite(wz):
            return 0.0
        if abs(v) < self.min_speed:
            return 0.0 if wz == 0 else previous_delta
        delta = math.atan(wz * self.wheelbase / (self.axle_factor * v))
        return max(-self.lock, min(self.lock, delta))

    def steering_for(self, delta):
        return max(-1.0, min(1.0, self.steer_left_sign * delta / self.lock))

    def delta_from_steering(self, steering):
        return self.steer_left_sign * max(-1.0, min(1.0, steering)) * self.lock

    def yaw_rate(self, v, delta):
        return self.axle_factor * v * math.tan(delta) / self.wheelbase

    # --- steer mode ----------------------------------------------------------------------------
    @property
    def axle_factor(self):
        return AXLE_FACTOR[self.mode]

    def set_mode(self, mode):
        if mode not in AXLE_FACTOR:
            raise ValueError(f'steer mode must be one of {sorted(AXLE_FACTOR)}')
        self.mode = mode

    def radius(self):
        """Minimum turning radius (m) in the current mode."""
        return self.wheelbase / (self.axle_factor * math.tan(self.lock))
