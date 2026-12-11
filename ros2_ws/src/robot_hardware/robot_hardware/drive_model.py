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
        # min_moving_throttle_<surface> (2026-12-09, optional; absent = min_moving_throttle): J35 found the car breaks
        # away on grass only at ~17-21 % duty, so a grass-only floor lets the Trader's 0.08 m/s dock request move the
        # car while base_node's safety reflex still sees 0.08 (<= safety_creep_mps) and lets it reach the back wall.
        self.min_throttle = float(setup.get(f'min_moving_throttle_{surface}', setup['min_moving_throttle']))
        # min_moving_throttle_<surface>_lock (2026-12-11, Johnny, optional; absent = no extra): at full steering lock the
        # wheels scrub, so the floor is this value near full lock. 12-11 11:15 (Johnny): ONLY near max steering, not a
        # linear ramp: the ramp gave 0.37-0.49 at half to 0.94 lock and drove the blind dock into a post arm at 0.65 m/s.
        # min_moving_throttle_lock_from (fraction of lock, default 0.85): at or above it the lock floor, below it min_throttle.
        self.min_throttle_lock = float(setup.get(f'min_moving_throttle_{surface}_lock', self.min_throttle))
        self.min_throttle_lock_from = float(setup.get('min_moving_throttle_lock_from', 0.85))
        self.ramp_s = float(setup['throttle_ramp_s'])
        self.min_speed = 0.05  # m/s; below this a command means stop
        self.mode = '4ws'

    # --- speed ---------------------------------------------------------------------------------
    def throttle_for(self, v, delta=0.0):
        """Feed-forward throttle fraction for a signed speed request (m/s). Same model in reverse (J5).
        delta: axle angle (rad); near full lock (>= min_throttle_lock_from of it) the stall floor is min_throttle_lock."""
        if not math.isfinite(v) or abs(v) < self.min_speed:
            return 0.0
        t = interp(self.inverse, min(abs(v), self.top_speed))
        k = min(1.0, abs(delta) / self.lock) if self.lock > 0 and math.isfinite(delta) else 0.0
        floor = self.min_throttle_lock if k >= self.min_throttle_lock_from else self.min_throttle
        return math.copysign(max(t, floor), v)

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

    # --- general 4WS: crab (same phase) and mixed, base_node allow_crab --------------------------
    def axle_angles(self, v, vy, wz):
        """Physical wheel angles (front, rear), rad, + = left, for body velocity v (forward), vy (left), wz with the
        axles at +-wheelbase/2: tan(front) = (vy + wz L/2) / v, tan(rear) = (vy - wz L/2) / v. vy = 0 is the
        opposite-phase pair (delta_for, -delta_for); wz = 0 is crab (both equal, heading constant, travel at
        atan(vy / v) off the heading, at most the lock: 15.8 deg = 0.28 m sideways per m).
        Past the lock the yaw part (difference) wins and the crab part (common) gives way, so a heading correction
        during a full-lock crab still acts (J40 2026-12-09: open-loop crab turned 3.5-44 deg).
        None below min_speed (the car cannot steer its path standing still)."""
        if not (math.isfinite(v) and math.isfinite(vy) and math.isfinite(wz)) or abs(v) < self.min_speed:
            return None
        t = math.tan(self.lock)
        diff = max(-t, min(t, wz * self.wheelbase / 2 / v))
        room = t - abs(diff)
        common = max(-room, min(room, vy / v))
        return math.atan(common + diff), math.atan(common - diff)

    def axle_values(self, front, rear):
        """Physical wheel angles -> steering units of the physical front and rear axle. steer(s) points the front
        at +delta and the rear at -delta (opposite phase, delta = steer_left_sign s lock), so equal values are
        opposite phase and opposite values are crab."""
        c = lambda s: max(-1.0, min(1.0, s))  # noqa: E731
        return c(self.steer_left_sign * front / self.lock), c(-self.steer_left_sign * rear / self.lock)

    def slip_angle(self, front_value, rear_value):
        """Direction of travel off the heading (rad, + = left) for physical axle values (inverse of axle_values):
        tan(beta) = (tan(front) + tan(rear)) / 2. 0 for any opposite-phase pair."""
        front = self.steer_left_sign * max(-1.0, min(1.0, front_value)) * self.lock
        rear = -self.steer_left_sign * max(-1.0, min(1.0, rear_value)) * self.lock
        return math.atan((math.tan(front) + math.tan(rear)) / 2)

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


def ramp_fraction(t, ramp_s):
    """0..1 share of a crab axle's angle t s after that axle's start (t < 0 = not started). ramp_s <= 0 = a step."""
    if t < 0:
        return 0.0
    return 1.0 if ramp_s <= 0 else min(1.0, t / ramp_s)


def stage_axles(front, rear, f_front, f_rear):
    """Crab entry staging (J40b 2026-12-10): scale only the CRAB (common) part of each axle by its fraction, keep the
    yaw (difference) part whole so the heading correction acts from the first tick. Angles in rad, + = left."""
    tf, tr = math.tan(front), math.tan(rear)
    common, diff = (tf + tr) / 2, (tf - tr) / 2
    return math.atan(common * f_front + diff), math.atan(common * f_rear - diff)


CRAB_REAR_SCALES = (0.82, 0.93)   # base_node crab_rear_scale (right) / crab_rear_scale_left defaults (J40b 2026-12-10)


def crab_locks_deg(setup, lock_rad, rear_scales=None):
    """The crab locks base_node reports in /drive/status (deg): every number under drive_setup.json crab_locks_deg
    (any nesting) or, without it, the travel direction at full crab per side [right, left]. With the front at the lock
    and the rear at atan(tan(lock) x rear scale) (J40b), capped by rear_axle_max_us / travel_us, the car travels at
    atan((tan front + tan rear) / 2) off its heading: 17.42 deg lock, scales 0.82 / 0.93 -> 15.9 / 16.9 deg.
    rear_scales None = the one steering lock (no per-direction rear scaling)."""
    found = []

    def walk(v):
        if isinstance(v, dict):
            for w in v.values():
                walk(w)
        elif isinstance(v, (list, tuple)):
            for w in v:
                walk(w)
        elif isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and 0 < abs(v) < 45:
            found.append(round(abs(float(v)), 2))

    walk((setup or {}).get('crab_locks_deg'))
    if found:
        return sorted(found)
    if not rear_scales:
        return [round(math.degrees(lock_rad), 2)]
    setup = setup or {}
    cap = lock_rad
    if setup.get('rear_axle_max_us') and setup.get('travel_us'):
        cap = lock_rad * min(1.0, float(setup['rear_axle_max_us']) / float(setup['travel_us']))
    t = math.tan(lock_rad)
    return [round(math.degrees(math.atan((t + min(math.tan(cap), t * s)) / 2)), 2) for s in rear_scales]
