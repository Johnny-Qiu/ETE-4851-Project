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
    def __init__(self, counts_per_m, forward_sign, slip_ratio=0.10, max_dt=0.5):
        if counts_per_m <= 0 or forward_sign not in (-1, 1):
            raise ValueError('bad encoder scale or sign')
        self.cpm = float(counts_per_m)
        self.sign = forward_sign
        self.slip_ratio = slip_ratio
        self.max_dt = max_dt
        self.prev = None  # (t, e1, e2)
        self.x = self.y = self.yaw = 0.0
        self.v = self.wz = 0.0
        self.axle_speeds = (0.0, 0.0)
        self.slipping = False

    def reset(self):
        self.prev = None
        self.v = self.wz = 0.0

    def update(self, t, e1, e2, delta, model):
        """t: seconds (line arrival), e1/e2: raw counts, delta: axle angle (rad, + left).
        Returns True when a new speed estimate was produced."""
        if self.prev is None or not 0 < t - self.prev[0] <= self.max_dt:
            self.prev = (t, e1, e2)
            self.v = self.wz = 0.0
            return False
        dt = t - self.prev[0]
        v1 = self.sign * wrap16(e1 - self.prev[1]) / self.cpm / dt
        v2 = self.sign * wrap16(e2 - self.prev[2]) / self.cpm / dt
        self.prev = (t, e1, e2)
        self.axle_speeds = (v1, v2)
        big = max(abs(v1), abs(v2))
        self.slipping = big > 0.05 and abs(v1 - v2) > self.slip_ratio * big
        v = min(v1, v2, key=abs) if self.slipping else (v1 + v2) / 2
        wz = model.yaw_rate(v, delta)
        mid = self.yaw + wz * dt / 2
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


def compass_to_yaw(h_deg, offset_rad=0.0):
    """BNO055 heading (deg, clockwise +) -> ROS yaw (rad, counter-clockwise +). Sign -1 per FW9 notes."""
    yaw = -math.radians(h_deg) + offset_rad
    return math.atan2(math.sin(yaw), math.cos(yaw))
