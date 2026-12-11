"""Offline tests for robot_hardware (no ROS, no serial). Run: python -m pytest test  (or python -m unittest)."""
import json
import math
import sys
import unittest
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(PKG))

from robot_hardware import protocol  # noqa: E402
from robot_hardware.drive_model import DriveModel, interp, ramp_fraction, stage_axles  # noqa: E402
from robot_hardware.heading_hold import HeadingHold, angle_diff  # noqa: E402
from robot_hardware.odometry import (HeadingJumpFilter, WheelOdometry, axle_values_from_pulses, compass_to_yaw,  # noqa: E402
                                     steering_from_pulses, wrap16)
from robot_hardware.safety import SafetyReflex  # noqa: E402

GEOMETRY = json.loads((REPO / 'johnny/config/robot_geometry.json').read_text())
SETUP = json.loads((REPO / 'johnny/config/drive_setup.json').read_text())
# J2 (2026-11-30) wiring: forward drive = NEGATIVE counts. The synthetic odometry tests below are written in
# that convention, so they pin it instead of the live drive_setup sign (+1 since the 2026-12-09 encoder rewire).
J2_FORWARD_SIGN = -1
# Steering pinned to the pre-J40b config (2026-12-10: travel 400 us, centres 1500/1500, lock 15.84 deg, no rear cap): the
# geometry / readback numbers below and the J2 log replay (test_real_logs) were written for it. The live values (J40b:
# travel 440, rear cap 425, trims 1520/1480, lock 17.42 = a linear guess, unmeasured) get their own checks.
GEOMETRY_PRE_J40B = dict(GEOMETRY, steering_lock_angle_deg=15.84, steering_travel_us_full_lock=400)
SETUP_PRE_J40B = {k: v for k, v in dict(SETUP, travel_us=400, front_center_us=1500, rear_center_us=1500).items()
                  if k != 'rear_axle_max_us'}
MOUNT = dict(x=0.1397, y=0.0, roll=math.pi, yaw=0.0)  # lidar_mount.json: upside down, yaw unset -> 0


class Protocol(unittest.TestCase):
    def test_frames_match_dashboard_copy(self):
        wasd = REPO / 'Updated Files' / 'wasd_demo'
        if not (wasd / 'vehicle_control.py').exists():
            self.skipTest('dashboard protocol copy not present')
        sys.path.insert(0, str(wasd))
        import vehicle_control  # noqa: E402
        for args in [(7, 1, 0), (7, 2, 1, (0, 0), (1500, 1500)), (0xffffffff, 99, 2, (-37.5, 100), (1100, 1900))]:
            self.assertEqual(protocol.frame(*args), vehicle_control.frame(*args))

    def test_arm_handshake(self):
        c = protocol.Control(session=9)
        line = ('H=+180.0 R=+000.0 P=+000.0 CAL=0/3/3/2 VALID=1 ERR=000 DRIVE=1 FW=9 S1=0000 S2=0000 '
                'E1=00010 E2=00020 ARM={a} D1=+000.0 D2=+000.0 CMDERR=000')
        c.next_frame()  # disarm frame sent
        c.receive(line.format(a=0), 0.0)
        self.assertTrue(c.confirmed_disarmed)
        c.request_arm(0.01)
        c.next_frame()
        c.receive(line.format(a=1), 0.05)
        self.assertEqual(c.state, 'armed')


class Drive(unittest.TestCase):
    def setUp(self):
        self.m = DriveModel(GEOMETRY, SETUP, 'pavement')

    def test_throttle_map_matches_j5(self):
        self.assertAlmostEqual(self.m.throttle_for(0.83), 0.5, places=6)
        self.assertAlmostEqual(self.m.throttle_for(1.67), 1.0, places=6)
        self.assertEqual(self.m.throttle_for(9.0), 1.0)
        self.assertAlmostEqual(self.m.throttle_for(-1.26), -0.75, places=6)
        self.assertEqual(self.m.throttle_for(0.02), 0.0)
        self.assertEqual(self.m.throttle_for(0.1), SETUP['min_moving_throttle'])  # below stall -> minimum
        grass = DriveModel(GEOMETRY, SETUP, 'grass')
        self.assertAlmostEqual(grass.throttle_for(1.51), 1.0, places=6)
        self.assertGreater(grass.throttle_for(1.0), self.m.throttle_for(1.0))

    def test_surface_throttle_floor(self):
        # min_moving_throttle_grass (optional): grass only; absent = min_moving_throttle on both surfaces
        self.assertEqual(DriveModel(GEOMETRY, SETUP, 'grass').min_throttle, SETUP.get('min_moving_throttle_grass', SETUP['min_moving_throttle']))
        setup = dict(SETUP, min_moving_throttle_grass=0.21)
        self.assertEqual(DriveModel(GEOMETRY, setup, 'grass').throttle_for(0.08), 0.21)
        self.assertEqual(DriveModel(GEOMETRY, setup, 'pavement').throttle_for(0.08), SETUP['min_moving_throttle'])
        self.assertEqual(DriveModel(GEOMETRY, setup, 'grass').throttle_for(0.02), 0.0)

    def test_ramp(self):
        t, steps = 0.0, 0
        while t < 1.0:
            t = self.m.ramp(t, 1.0, 0.04)
            steps += 1
        self.assertEqual(steps, math.ceil(SETUP['throttle_ramp_s'] / 0.04 - 1e-9))
        self.assertEqual(self.m.ramp(1.0, 0.2, 0.04), 0.2)    # slowing is immediate
        self.assertEqual(self.m.ramp(0.5, -0.5, 0.04), 0.0)   # reversal passes through zero
        self.assertEqual(self.m.ramp(0.5, 0.0, 0.04), 0.0)

    def test_live_steering_geometry_is_consistent(self):
        m = DriveModel(GEOMETRY, SETUP, 'pavement')
        self.assertAlmostEqual(m.min_radius, GEOMETRY['wheelbase_m'] / (2 * math.tan(math.radians(GEOMETRY['steering_lock_angle_deg']))))
        self.assertAlmostEqual(m.delta_for(1.0, 1.0 / m.min_radius), m.lock, places=9)

    def test_steering_geometry(self):
        self.m = DriveModel(GEOMETRY_PRE_J40B, SETUP_PRE_J40B, 'pavement')
        self.assertAlmostEqual(self.m.min_radius, 0.3965, delta=0.001)
        v = 1.0
        d = self.m.delta_for(v, v / self.m.min_radius)
        self.assertAlmostEqual(d, self.m.lock, places=9)
        self.assertEqual(self.m.delta_for(v, 10.0), self.m.lock)            # clamped
        self.assertAlmostEqual(self.m.delta_for(-v, v / self.m.min_radius), -self.m.lock)  # reverse
        self.assertEqual(self.m.steering_for(self.m.lock), SETUP_PRE_J40B['steer_left_sign'] * 1.0)
        for s in (-1, -0.3, 0, 0.7, 1):
            self.assertAlmostEqual(self.m.steering_for(self.m.delta_from_steering(s)), s)
        self.assertEqual(self.m.delta_for(0.0, 0.5, previous_delta=0.1), 0.1)  # standstill keeps angle
        self.assertAlmostEqual(self.m.yaw_rate(v, self.m.lock), v / self.m.min_radius)


class SteerMode(unittest.TestCase):
    """Event 2: /drive/steer_mode front (uphill) / rear (reverse leg)."""
    def setUp(self):
        self.m = DriveModel(GEOMETRY, SETUP, 'pavement')

    def test_single_axle_kinematics(self):
        v, wz = 1.0, 0.8
        d4 = self.m.delta_for(v, wz)
        for mode in ('front', 'rear'):
            self.m.set_mode(mode)
            d1 = self.m.delta_for(v, wz)
            self.assertAlmostEqual(math.tan(d1), 2 * math.tan(d4))         # one axle needs twice the tan
            self.assertAlmostEqual(self.m.yaw_rate(v, d1), wz)               # and gives back the same yaw rate
            self.assertAlmostEqual(self.m.radius(), 2 * self.m.min_radius)
            self.assertGreater(self.m.delta_for(-v, -wz), 0)                  # reverse, turning right: same sign rule
        self.assertRaises(ValueError, self.m.set_mode, 'crab')

    def test_pulses_hold_other_axle_centred(self):
        c = protocol.Control(session=1)
        c.settings.update(travel=200, front=1, rear=-1)
        c.steering = 0.5
        self.assertEqual(c.pulses(), [1600, 1400])
        c.set_steer_mode('front')
        self.assertEqual(c.pulses(), [1600, 1500])
        c.set_steer_mode('rear')
        self.assertEqual(c.pulses(), [1500, 1400])
        c.stop()                                                               # disarm -> both axles again
        c.steering = 0.5
        self.assertEqual(c.pulses(), [1600, 1400])
        self.assertRaises(ValueError, c.set_steer_mode, 'x')

    def test_physical_mode_maps_to_servo(self):
        """Front = LiDAR end; S1 turns the physical rear (2026-12-02), so 'front' must drive S2."""
        self.assertEqual(SETUP['s1_axle'], 'rear')
        self.assertEqual(protocol.servo_mode('front', 'rear'), 'rear')
        self.assertEqual(protocol.servo_mode('rear', 'rear'), 'front')
        self.assertEqual(protocol.servo_mode('4ws', 'rear'), '4ws')
        self.assertEqual(protocol.servo_mode('front', 'front'), 'front')
        c = protocol.Control(session=1)
        c.settings.update(travel=200, front=1, rear=-1)
        c.set_steer_mode(protocol.servo_mode('front', SETUP['s1_axle']))
        c.steering = 0.5
        self.assertEqual(c.pulses(), [1500, 1400])  # S1 (physical rear) centred, S2 (physical front) steers

    def test_readback_single_axle(self):
        t = SETUP['travel_us']
        fc, rc = SETUP['front_center_us'], SETUP['rear_center_us']
        s1 = round(fc + 0.5 * t * SETUP['front'])
        s2 = round(rc + 0.5 * t * SETUP['rear'])
        self.assertAlmostEqual(steering_from_pulses(s1, rc, SETUP, 'front'), 0.5, delta=0.01)
        self.assertAlmostEqual(steering_from_pulses(fc, s2, SETUP, 'rear'), 0.5, delta=0.01)
        self.assertAlmostEqual(steering_from_pulses(s1, rc, SETUP), 0.25, delta=0.01)  # 4ws would read half


class Odometry(unittest.TestCase):
    def setUp(self):
        self.m = DriveModel(GEOMETRY, SETUP)
        self.cpm = GEOMETRY['encoder_counts_per_meter']

    def test_wrap(self):
        self.assertEqual(wrap16(5 - 65530), 11)
        self.assertEqual(wrap16(65530 - 5), -11)

    def test_straight_forward_negative_counts(self):
        o = WheelOdometry(self.cpm, J2_FORWARD_SIGN)
        e = 0
        o.update(0.0, e, e, 0.0, self.m)
        for k in range(1, 26):   # 1 s at 25 Hz, 1 m/s forward = negative counts with wrap
            e = (e - round(self.cpm / 25)) % 65536
            o.update(k / 25, e, e, 0.0, self.m)
        self.assertAlmostEqual(o.v, 1.0, delta=0.01)
        self.assertAlmostEqual(o.x, 1.0, delta=0.02)
        self.assertAlmostEqual(o.y, 0.0, places=6)

    def test_per_encoder_signs(self):
        """E1 counting up and E2 counting down for the same forward motion (2026-12-10 car wiring)."""
        m = DriveModel(GEOMETRY, SETUP)
        o = WheelOdometry(1000.0, -1, signs=(1, -1))
        o.update(0.0, 100, 100, 0.0, m)
        self.assertTrue(o.update(0.1, 150, 50, 0.0, m))
        self.assertAlmostEqual(o.v, 0.5)
        self.assertFalse(o.slipping)
        with self.assertRaises(ValueError):
            WheelOdometry(1000.0, -1, signs=(1, 0))

    def test_launch_slip_uses_slower_axle(self):
        o = WheelOdometry(self.cpm, 1)
        o.update(0.0, 0, 0, 0.0, self.m)
        o.update(0.04, round(1.16 * self.cpm * 0.04), round(0.32 * self.cpm * 0.04), 0.0, self.m)  # J5 numbers
        self.assertTrue(o.slipping)
        self.assertAlmostEqual(o.v, 0.32, delta=0.01)

    def test_single_encoder_ignores_dead_axle(self):
        for enc, live in (('e1', 0), ('e2', 1)):
            o = WheelOdometry(self.cpm, J2_FORWARD_SIGN, encoder=enc)
            o.update(0.0, 0, 0, 0.0, self.m)
            e = 0
            for k in range(1, 26):   # 1 m/s forward on the live axle, the other reads 0 (shorted A/B)
                e = (e - round(self.cpm / 25)) % 65536
                counts = [0, 0]; counts[live] = e
                o.update(k / 25, counts[0], counts[1], 0.0, self.m)
            self.assertFalse(o.slipping)
            self.assertAlmostEqual(o.v, 1.0, delta=0.01)
            self.assertAlmostEqual(o.x, 1.0, delta=0.02)
        with self.assertRaises(ValueError):
            WheelOdometry(self.cpm, 1, encoder='front')

    def test_full_lock_circle_closes(self):
        o = WheelOdometry(self.cpm, 1)
        o.update(0.0, 0, 0, self.m.lock, self.m)
        v, dt = 0.5, 0.04
        n = round(2 * math.pi * self.m.min_radius / v / dt)
        e = 0.0
        for k in range(1, n + 1):
            e += v * dt * self.cpm
            o.update(k * dt, round(e) % 65536, round(e) % 65536, self.m.lock, self.m)
        self.assertLess(math.hypot(o.x, o.y), 0.05)
        self.assertGreater(o.wz, 0)  # left lock turns left

    def test_steering_readback_and_compass(self):
        s = steering_from_pulses(1500 + 200, 1500 - 200, SETUP_PRE_J40B)
        self.assertAlmostEqual(s, 0.5)
        self.assertIsNone(steering_from_pulses(0, 0, SETUP_PRE_J40B))
        self.assertAlmostEqual(compass_to_yaw(90.0), -math.pi / 2)  # clockwise heading -> negative yaw


class HeadingJumps(unittest.TestCase):
    def test_real_turn_passes(self):
        f = HeadingJumpFilter()
        out = [f.update(i * 0.04, 4.2 * i * 0.04) for i in range(50)]   # full-lock turn at top speed
        self.assertAlmostEqual(out[-1], math.atan2(math.sin(4.2 * 49 * 0.04), math.cos(4.2 * 49 * 0.04)))
        self.assertEqual(f.jumps, 0)

    def test_snap_removed_like_grass_4(self):
        f = HeadingJumpFilter()
        yaw = 0.0
        for i in range(25):
            yaw = f.update(i * 0.04, 0.5 * i * 0.04)
        snapped = f.update(1.0, 0.5 * 1.0 + math.radians(115.6))    # one frame, +115.6 deg (grass_4)
        self.assertAlmostEqual(snapped, yaw, places=6)                # held; that frame's 0.02 rad of turn is lost
        self.assertEqual(f.jumps, 1)
        self.assertAlmostEqual(f.update(1.04, 0.5 * 1.04 + math.radians(115.6)), 0.5 * 1.04 - 0.02, places=6)

    def test_wrap_is_not_a_jump(self):
        f = HeadingJumpFilter()
        f.update(0.0, math.pi - 0.01)
        self.assertAlmostEqual(f.update(0.04, -math.pi + 0.01), -math.pi + 0.01)
        self.assertEqual(f.jumps, 0)

    def test_after_outage_accepts_new_heading(self):
        f = HeadingJumpFilter()
        f.update(0.0, 0.0)
        self.assertAlmostEqual(f.update(1.0, 2.0), 2.0)
        self.assertEqual(f.jumps, 0)


class Safety(unittest.TestCase):
    def scan_with(self, points, n=360):
        """Laser-frame scan (one return per degree) with given base_link points; everything else empty."""
        ranges = [math.inf] * n
        for bx, by in points:
            lx, ly = bx - MOUNT['x'], -(by - MOUNT['y'])  # inverse of the upside-down mount (yaw 0)
            i = round(math.degrees(math.atan2(ly, lx))) % n
            ranges[i] = math.hypot(lx, ly)
        return ranges, 0.0, math.radians(1.0)

    def test_obstacle_ahead_limits_speed(self):
        s = SafetyReflex(MOUNT)
        r, a0, inc = self.scan_with([(0.87, 0.0)])  # 0.7 m ahead of the bumper (front_x 0.17)
        self.assertAlmostEqual(s.update_scan(0.0, r, a0, inc), 0.7, delta=0.01)
        lim = s.speed_limit(0.05, 1.67)
        self.assertLess(lim, 1.67)
        self.assertGreater(lim, 0.5)
        self.assertLess(s.required_distance(1.67), 0.9)  # full speed needs ~0.89 m clear (J7 + 0.25 s + 0.1 m)
        self.assertAlmostEqual(s.required_distance(lim), 0.7, delta=0.02)

    def test_close_obstacle_stops_and_far_is_free(self):
        s = SafetyReflex(MOUNT)
        s.update_scan(0.0, *self.scan_with([(0.25, 0.0)]))
        self.assertEqual(s.speed_limit(0.0, 1.0), 0.0)
        s.update_scan(0.0, *self.scan_with([(6.0, 0.0)]))
        self.assertGreaterEqual(s.speed_limit(0.0, 1.0), 1.67)

    def test_side_obstacle_ignored_and_mirror(self):
        s = SafetyReflex(MOUNT)
        s.update_scan(0.0, *self.scan_with([(0.6, 0.5), (0.6, -0.5)]))
        self.assertEqual(s.clear_distance, math.inf)
        # upside down: a return at laser +angle is on the car's RIGHT (negative y)
        from robot_hardware.safety import to_base
        self.assertLess(to_base(MOUNT, 1.0, math.radians(30))[1], 0)

    def test_margin_stops_without_creep(self):
        """Default (creep 0): a wall 0.08 m ahead of the bumper (inside the 0.10 m margin) stops even a 0.08 m/s dock."""
        s = SafetyReflex(MOUNT)
        s.update_scan(0.0, *self.scan_with([(0.25, 0.0)]))
        self.assertAlmostEqual(s.clear_distance, 0.08, delta=0.01)
        self.assertEqual(s.speed_limit(0.0, 0.08), 0.0)

    def test_creep_lets_the_dock_through(self):
        s = SafetyReflex(MOUNT, creep_mps=0.10)
        for clear in (0.5, 0.15, 0.08, 0.04):        # bumper -> wall
            s.update_scan(0.0, *self.scan_with([(0.17 + clear, 0.0)]))
            self.assertGreaterEqual(s.speed_limit(0.0, 0.08), 0.08, clear)
        s.update_scan(0.0, *self.scan_with([(0.18, 0.10)]))    # 0.01 m ahead of the bumper, off-axis (seen past range_min): stop
        self.assertAlmostEqual(s.clear_distance, 0.01, delta=0.005)
        self.assertEqual(s.speed_limit(0.0, 0.08), 0.0)
        s.update_scan(0.0, *self.scan_with([(0.25, 0.0)]))
        self.assertEqual(s.speed_limit(0.0, 0.3), 0.0)                 # faster than the creep: old rule (stop)

    def test_creep_robot_at_cruise_still_stops(self):
        """A robot 0.3 m ahead: a 1.0 m/s request is still cut to what can stop (creep only covers <= 0.10)."""
        s0, s1 = SafetyReflex(MOUNT), SafetyReflex(MOUNT, creep_mps=0.10)
        for s in (s0, s1):
            s.update_scan(0.0, *self.scan_with([(0.47, 0.0)]))
        self.assertEqual(s0.speed_limit(0.0, 1.0), s1.speed_limit(0.0, 1.0))
        self.assertLess(s1.speed_limit(0.0, 1.0), 0.5)
        for s in (s0, s1):
            s.update_scan(0.0, *self.scan_with([(0.25, 0.0)]))
        self.assertEqual(s1.speed_limit(0.0, 1.0), 0.0)

    def test_creep_stale_scan_and_reverse_unchanged(self):
        s = SafetyReflex(MOUNT, creep_mps=0.10)
        self.assertEqual(s.speed_limit(0.0, 0.08), 0.0)                # never saw a scan
        s.update_scan(0.0, *self.scan_with([]))
        self.assertEqual(s.speed_limit(1.0, 0.08), 0.0)                # 1 s old
        self.assertEqual(s.speed_limit(1.0, -0.08), s.reverse_cap)

    def test_stale_scan_and_reverse(self):
        s = SafetyReflex(MOUNT)
        self.assertEqual(s.speed_limit(0.0, 1.0), 0.0)  # never saw a scan
        s.update_scan(0.0, *self.scan_with([]))
        self.assertEqual(s.speed_limit(1.0, 1.0), 0.0)  # 1 s old
        self.assertEqual(s.speed_limit(1.0, -1.0), s.reverse_cap)


class HeadingHoldTest(unittest.TestCase):
    """Plant: measured drift as a steering bias, first-order servo lag (assumed 0.15 s, J6 unmeasured)."""

    def drive(self, hold, bias_deg, v=1.67, dist=5.0, lag=0.15, wz_cmd=0.0):
        m = DriveModel(GEOMETRY, SETUP)
        dt, yaw, y, x, delta = 0.04, 0.0, 0.0, 0.0, 0.0
        bias = math.radians(bias_deg)
        while x < dist:
            target = m.delta_for(v, wz_cmd) + (hold.correction(v, wz_cmd, yaw, dt, m) if hold else 0.0)
            target = max(-m.lock, min(m.lock, target))
            delta += (target - delta) * (1 - math.exp(-dt / lag))
            wz = m.yaw_rate(v, delta + bias)
            yaw += wz * dt
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
        return math.degrees(yaw), y

    def test_measured_drift_without_hold(self):
        # 0.45 deg axle bias reproduces ~20 deg per 5 m, inside the measured 7-31 deg range
        yaw, _ = self.drive(None, 0.45)
        self.assertTrue(7 < abs(yaw) < 31, yaw)

    def test_hold_cancels_drift_both_ways(self):
        for bias in (0.45, -0.45, 0.9, -0.9):
            yaw, y = self.drive(HeadingHold(), bias)
            self.assertLess(abs(yaw), 1.0, (bias, yaw))
            self.assertLess(abs(y), 0.25, (bias, y))

    def test_hold_releases_for_turns(self):
        h = HeadingHold()
        m = DriveModel(GEOMETRY, SETUP)
        h.correction(1.0, 0.0, 0.0, 0.04, m)
        self.assertIsNotNone(h.target)
        self.assertEqual(h.correction(1.0, 0.5, 0.3, 0.04, m), 0.0)
        self.assertIsNone(h.target)
        self.assertEqual(h.correction(1.0, 0.0, None, 0.04, m), 0.0)  # no IMU -> no hold

    def test_race_keeps_launch_heading_while_stopped_and_reversing(self):
        model = DriveModel(GEOMETRY, SETUP)
        hold = HeadingHold(keep_target_on_stop=True)
        start = math.radians(179.)
        after_coast = math.radians(-179.)
        hold.correction(1.67, 0., start, .04, model)
        hold.correction(1.67, 0., after_coast, .04, model)
        self.assertNotEqual(hold.integral, 0.)
        for _ in range(20):
            self.assertEqual(hold.correction(0., 0., after_coast, .04, model), 0.)
        self.assertEqual(hold.target, start)
        self.assertEqual(hold.integral, 0.)
        reverse = hold.correction(-1.67, 0., after_coast, .04, model)
        self.assertLess(model.yaw_rate(-1.67, reverse), 0.)
        self.assertEqual(hold.target, start)
        hold.reset()
        self.assertEqual(hold.correction(-1.67, 0., after_coast, .04, model), 0.)
        self.assertEqual(hold.target, after_coast)

    def test_default_stops_recapture_and_race_turns_and_invalid_imu_reset(self):
        model = DriveModel(GEOMETRY, SETUP)
        hold = HeadingHold()
        hold.correction(1.67, 0., 0., .04, model)
        hold.correction(0., 0., .03, .04, model)
        self.assertIsNone(hold.target)
        self.assertEqual(hold.correction(-1.67, 0., .03, .04, model), 0.)
        hold = HeadingHold(keep_target_on_stop=True)
        for command, heading in ((.5, 0.), (0., None), (0., float('nan'))):
            hold.correction(1.67, 0., 0., .04, model)
            self.assertEqual(hold.correction(0., command, heading, .04, model), 0.)
            self.assertIsNone(hold.target)

    def test_correction_is_bounded(self):
        h = HeadingHold()
        m = DriveModel(GEOMETRY, SETUP)
        h.correction(1.0, 0.0, 0.0, 0.04, m)
        self.assertLessEqual(abs(h.correction(1.0, 0.0, math.radians(60), 0.04, m)), h.max_delta + 1e-12)
        self.assertAlmostEqual(angle_diff(math.radians(179), math.radians(-179)), math.radians(-2))


if __name__ == '__main__':
    unittest.main()


class Crab(unittest.TestCase):
    """base_node allow_crab (2026-12-09, Event 4 passing): same-phase steering from cmd_vel linear.y."""
    def setUp(self):
        self.m = DriveModel(GEOMETRY, SETUP, 'grass')

    def test_axle_angles_opposite_phase_and_crab(self):
        f, r = self.m.axle_angles(1.0, 0.0, 0.8)
        self.assertAlmostEqual(f, self.m.delta_for(1.0, 0.8))
        self.assertAlmostEqual(r, -f)
        f, r = self.m.axle_angles(1.0, 0.2, 0.0)
        self.assertAlmostEqual(f, r)
        self.assertAlmostEqual(f, math.atan(0.2))
        f, r = self.m.axle_angles(1.0, 0.9, 0.0)                 # past the lock: clamped
        self.assertAlmostEqual(f, self.m.lock)
        self.assertIsNone(self.m.axle_angles(0.01, 0.2, 0.0))    # standing still
        f, r = self.m.axle_angles(-1.0, 0.2, 0.0)                # reverse toward back-left: wheels point right
        self.assertLess(f, 0)

    def test_heading_correction_wins_at_full_lock_crab(self):
        v = 1.0
        f, r = self.m.axle_angles(v, 2.0, 0.0)                     # crab asked past the lock: both at the lock
        self.assertAlmostEqual(f, self.m.lock)
        self.assertAlmostEqual(r, self.m.lock)
        f, r = self.m.axle_angles(v, 2.0, -0.3)                    # + a right-turn correction (J40 drift was left)
        self.assertLessEqual(max(abs(f), abs(r)), self.m.lock + 1e-9)
        yaw_rate = v * (math.tan(f) - math.tan(r)) / self.m.wheelbase
        self.assertAlmostEqual(yaw_rate, -0.3, places=6)          # the correction is kept in full
        self.assertGreater(min(f, r), 0.0)                         # still crabbing left

    def test_values_pulses_readback_round_trip(self):
        for beta in (0.2, -0.2, 0.0):
            pf, pr = self.m.axle_values(beta, beta)
            if beta:
                self.assertAlmostEqual(pf, -pr)                   # crab = opposite axle values
            c = protocol.Control(session=1)
            c.settings.update(motor1=SETUP['motor1'], motor2=SETUP['motor2'], front=SETUP['front'], rear=SETUP['rear'],
                              travel=int(SETUP['travel_us']), front_center=int(SETUP['front_center_us']),
                              rear_center=int(SETUP['rear_center_us']))
            c.state = 'armed'
            s1, s2 = (pr, pf) if SETUP.get('s1_axle', 'front') == 'rear' else (pf, pr)
            c.steer_channels(s1, s2)
            values = axle_values_from_pulses(*c.pulses(), SETUP)
            self.assertAlmostEqual(self.m.slip_angle(*values), beta, delta=0.01)
            self.assertAlmostEqual(steering_from_pulses(*c.pulses(), SETUP), 0.0, delta=0.01)  # no yaw readback
            c.steer(0.3)                                           # back to the single value: opposite phase
            self.assertAlmostEqual(self.m.slip_angle(*axle_values_from_pulses(*c.pulses(), SETUP)), 0.0, delta=0.01)
        self.assertAlmostEqual(self.m.slip_angle(0.5, 0.5), 0.0)  # equal values = opposite phase

    def test_steer_mode_hold_still_applies(self):
        c = protocol.Control(session=1)
        c.settings.update(travel=200, front=1, rear=-1)
        c.state = 'armed'
        c.steer_channels(0.5, -0.5)
        self.assertEqual(c.pulses(), [1600, 1600])                 # both servos the same way = same phase
        c.set_steer_mode('front')
        self.assertEqual(c.pulses(), [1600, 1500])
        c.stop()
        self.assertIsNone(c.channel_steering)

    def test_odometry_crab_moves_sideways_keeps_heading(self):
        cpm = GEOMETRY['encoder_counts_per_meter']
        o = WheelOdometry(cpm, 1)
        beta = math.radians(15)
        o.update(0.0, 0, 0, 0.0, self.m, beta)
        e = 0.0
        for k in range(1, 26):
            e += cpm / 25
            o.update(k / 25, round(e), round(e), 0.0, self.m, beta)
        self.assertAlmostEqual(o.x, math.cos(beta), delta=0.03)
        self.assertAlmostEqual(o.y, math.sin(beta), delta=0.03)
        self.assertAlmostEqual(o.yaw, 0.0)

    def test_reflex_checks_the_travel_direction(self):
        s = SafetyReflex(MOUNT, 'grass')
        # point 0.6 m ahead, 0.2 m left (base_link): outside the straight corridor, in the crab-left one
        x, y = 0.6, 0.2
        lx, ly = x - MOUNT['x'], -y                                 # upside-down mount: laser y = -base y
        r, a = math.hypot(lx, ly), math.atan2(ly, lx)
        s.update_scan(0.0, [r], a, 0.01)
        self.assertEqual(s.clear_distance, math.inf)
        self.assertGreater(s.speed_limit(0.05, 1.5), 1.4)
        self.assertLess(s.speed_limit(0.05, 1.5, math.radians(15.8)), 1.4)
        self.assertLess(s.clear_distance, 0.5)
        self.assertGreater(s.speed_limit(0.05, 1.5, math.radians(-15.8)), 1.4)  # crab right: clear again


class CrabStaging(unittest.TestCase):
    """J40b 2026-12-10: crab entry staging (front leads, ramped) keeps the yaw correction whole."""

    def test_ramp_fraction(self):
        self.assertEqual(ramp_fraction(-0.1, 0.5), 0.0)
        self.assertAlmostEqual(ramp_fraction(0.25, 0.5), 0.5)
        self.assertEqual(ramp_fraction(2.0, 0.5), 1.0)
        self.assertEqual(ramp_fraction(0.0, 0.0), 1.0)

    def test_stage_axles(self):
        c = math.radians(15)
        f, r = stage_axles(c, c, 1.0, 0.0)                         # front leads, rear not started: rear straight
        self.assertAlmostEqual(f, c)
        self.assertAlmostEqual(r, 0.0)
        f, r = stage_axles(c, c, 1.0, 1.0)
        self.assertAlmostEqual(f, c)
        self.assertAlmostEqual(r, c)
        d = 0.05                                                   # a yaw correction (difference) survives staging
        f, r = stage_axles(math.atan(math.tan(c) + d), math.atan(math.tan(c) - d), 0.0, 0.0)
        self.assertAlmostEqual(math.tan(f), d)
        self.assertAlmostEqual(math.tan(r), -d)

    def test_per_channel_travel_limit(self):
        c = protocol.Control()
        c.settings.update(travel=440, front_center=1520, rear_center=1480, front_max=425)
        c.steering = 1.0
        self.assertEqual(c.pulses(), [1520 + 425, 1480 - 440])   # 'front' channel capped, 'rear' gets full travel
        c.steering = -1.0
        self.assertEqual(c.pulses(), [1520 - 425, 1480 + 440])

