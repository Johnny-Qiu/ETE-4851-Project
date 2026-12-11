"""Wheel odometry from FW9 telemetry (E1/E2 16-bit encoder counts, S1/S2 servo pulses). Pure Python.

Speed: one encoder per axle. When the axles disagree by more than slip_ratio (launch slip spins one axle,
J5), the slower one is used; otherwise the mean. Yaw rate: kinematic, from the steering actually output by
the board (S1/S2 readback) and the measured lock. Steering play (J5 drift 7-31 deg / 5 m) makes this yaw
rate uncertain, so its covariance is large: the EKF should take yaw mostly from the IMU.
"""
import math


def wrap16(delta):
    return (delta + 32768) % 65536 - 32768


class WheelOdometry:
    def __init__(self, counts_per_m, forward_sign, slip_ratio=0.10, max_dt=0.5, encoder='both', signs=None):
        """encoder: 'both' (default: slip rule over E1/E2), or 'e1' / 'e2' to trust one axle only
        (drive_setup odom_encoder; used while the other encoder is broken, 2026-12-09: E2 A/B shorted).
        signs: optional (E1, E2) forward signs when the two encoders count opposite ways (car-only
        drive_setup odom_encoder_signs; 2026-12-10: the E1 pair is rewired reversed and glued in); else both = forward_sign."""
        signs = (forward_sign, forward_sign) if signs is None else tuple(int(s) for s in signs)
        if counts_per_m <= 0 or forward_sign not in (-1, 1) or len(signs) != 2 or any(s not in (-1, 1) for s in signs):
            raise ValueError('bad encoder scale or sign')
        if encoder not in ('both', 'e1', 'e2'):
            raise ValueError(f'bad odom encoder {encoder!r}: use both, e1 or e2')
        self.encoder = encoder
        self.cpm = float(counts_per_m)
        self.sign = forward_sign
        self.signs = signs
        self.slip_ratio = slip_ratio
        self.max_dt = max_dt
        self.prev = None  # (t, e1, e2)
        self.x = self.y = self.yaw = 0.0
        self.v = self.wz = 0.0
        self.beta = 0.0
        self.axle_speeds = (0.0, 0.0)
        self.slipping = False

    def reset(self):
        self.prev = None
        self.v = self.wz = 0.0

    def update(self, t, e1, e2, delta, model, beta=0.0):
        """t: seconds (line arrival), e1/e2: raw counts, delta: axle angle (rad, + left), beta: direction of travel
        off the heading (crab, rad, + left; 0 = opposite phase). Returns True when a new speed estimate was produced."""
        self.beta = beta
        if self.prev is None or not 0 < t - self.prev[0] <= self.max_dt:
            self.prev = (t, e1, e2)
            self.v = self.wz = 0.0
            return False
        dt = t - self.prev[0]
        v1 = self.signs[0] * wrap16(e1 - self.prev[1]) / self.cpm / dt
        v2 = self.signs[1] * wrap16(e2 - self.prev[2]) / self.cpm / dt
        self.prev = (t, e1, e2)
        self.axle_speeds = (v1, v2)
        if self.encoder == 'both':
            big = max(abs(v1), abs(v2))
            self.slipping = big > 0.05 and abs(v1 - v2) > self.slip_ratio * big
            v = min(v1, v2, key=abs) if self.slipping else (v1 + v2) / 2
        else:  # one axle only: no slip check possible
            self.slipping = False
            v = v1 if self.encoder == 'e1' else v2
        wz = model.yaw_rate(v, delta)
        mid = self.yaw + wz * dt / 2 + beta  # wheels roll along the travel direction: encoder speed = path speed
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))
        self.v, self.wz = v, wz
        return True

    def covariances(self):
        """(var vx, var wz). vx: J2 scale spread 0.3 % + 2 cm/s; more while the axles disagree.
        wz: steering play; ~0.1 rad/s per m/s plus a floor."""
        sv = 0.02 + 0.01 * abs(self.v) + (0.1 * abs(self.v) if self.slipping else 0.0)
        sw = 0.05 + 0.1 * abs(self.v)
        return sv * sv, sw * sw


def axle_values_from_pulses(s1, s2, setup):
    """Board readback pulses -> (physical front, physical rear) axle values in steering units (crab odometry).
    Equal values = opposite phase. S1 is on the physical rear when drive_setup s1_axle == 'rear'. None if disarmed."""
    if not s1 or not s2:
        return None
    travel = setup['travel_us']
    ch1 = (s1 - setup['front_center_us']) / (travel * setup['front'])
    ch2 = (s2 - setup['rear_center_us']) / (travel * setup['rear'])
    return (ch2, ch1) if setup.get('s1_axle', 'front') == 'rear' else (ch1, ch2)


def steering_from_pulses(s1, s2, setup, mode='4ws'):
    """Board readback pulses -> dashboard steering units (-1..1). 0 pulses (disarmed) -> None.
    Single-axle steer modes read the steered axle only (the other is centred)."""
    if not s1 or not s2:
        return None
    travel = setup['travel_us']
    f = (s1 - setup['front_center_us']) / (travel * setup['front'])
    r = (s2 - setup['rear_center_us']) / (travel * setup['rear'])
    s = f if mode == 'front' else r if mode == 'rear' else (f + r) / 2
    return max(-1.0, min(1.0, s))


class HeadingJumpFilter:
    """Removes IMU heading steps faster than the car can turn, keeping the published yaw continuous.

    J10 grass_4 (2026-12-07): once the BNO055 reported CAL 3/3/3/1, its NDOF heading snapped +90..+165 deg in one
    40-80 ms frame every ~2 s while driving (wheel odometry smooth, none while standing still). The EKF fuses IMU yaw
    differentially, so each snap became a real turn and the car steered off the square. Fastest real turn: 1.67 m/s
    at the 0.40 m minimum radius = 4.2 rad/s; max_rate 6 rad/s leaves margin. Slow compass drag still passes.
    After a gap longer than max_gap (telemetry outage) the next sample is accepted as is."""

    def __init__(self, max_rate=6.0, margin=0.05, max_gap=0.5):
        self.max_rate, self.margin, self.max_gap = max_rate, margin, max_gap
        self.prev = None      # (t, raw yaw)
        self.offset = 0.0
        self.jumps = 0

    def update(self, t, raw_yaw):
        if self.prev is not None:
            dt = t - self.prev[0]
            d = math.atan2(math.sin(raw_yaw - self.prev[1]), math.cos(raw_yaw - self.prev[1]))
            if 0 <= dt <= self.max_gap and abs(d) > self.max_rate * dt + self.margin:
                self.offset -= d
                self.jumps += 1
        self.prev = (t, raw_yaw)
        y = raw_yaw + self.offset
        return math.atan2(math.sin(y), math.cos(y))


def compass_to_yaw(h_deg, offset_rad=0.0):
    """BNO055 heading (deg, clockwise +) -> ROS yaw (rad, counter-clockwise +). Sign -1 per FW9 notes."""
    yaw = -math.radians(h_deg) + offset_rad
    return math.atan2(math.sin(yaw), math.cos(yaw))
