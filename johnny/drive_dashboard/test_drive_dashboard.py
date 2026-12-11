"""Bridge-level checks for the combined dashboard. Demo Bridge only; never opens hardware.

Run on the Pi:  python3 -m unittest johnny/drive_dashboard/test_drive_dashboard.py
"""
import sys
import threading
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'Updated Files' / 'wasd_demo'))
sys.path.insert(0, str(HERE))
from dashboard import Bridge  # noqa: E402
import json  # noqa: E402
from drive_dashboard import (DRIVE_ACTIONS, DRIVE_SETUP, apply_drive_command, apply_drive_setup,  # noqa: E402
                             read_tug_status, set_camera, set_lidar_yaw, ups_status)


class CameraControlValidationTests(unittest.TestCase):
    """Validation happens before any v4l2-ctl call, so these never touch a camera."""
    def good(self, **change):
        return dict(dict(camera='front', auto=False, exposure=330, gain=30, brightness=128), **change)

    def test_exposure_capped_at_one_30fps_frame(self):
        with self.assertRaises(ValueError):
            set_camera(self.good(exposure=331))

    def test_rejects_unknown_camera_and_bad_types(self):
        for bad in (self.good(camera='side'), self.good(auto='yes'), self.good(gain=101),
                    self.good(brightness=-1), self.good(exposure=12.5)):
            with self.assertRaises(ValueError):
                set_camera(bad)


class TugStatusTests(unittest.TestCase):
    """--tug view reads the demo's status file; never opens the serial port."""
    def write(self, d, **st):
        p = Path(d) / 'tug_status.json'
        p.write_text(json.dumps(dict(dict(wall=100.0, phase='pull', fields={'H': '+090.0'}, target_h=88.0,
                                          err_deg=2.0, throttle=1.0, steering=-0.1), **st)))
        return p

    def test_fresh_pull_and_stale_and_stopped(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            p = self.write(d)
            fields, fresh, tug = read_tug_status(p, 100.5)
            self.assertTrue(fresh)
            self.assertEqual(fields['H'], '+090.0')
            self.assertEqual(tug['target_h'], 88.0)
            self.assertFalse(read_tug_status(p, 102.0)[1])         # 2 s old
            self.assertFalse(read_tug_status(self.write(d, phase='stopped'), 100.1)[1])
            self.assertEqual(read_tug_status(Path(d) / 'missing.json', 0), ({}, False, None))


class UpsDecodeTests(unittest.TestCase):
    """Waveshare UPS HAT (E) register decoding; no I2C needed."""
    @staticmethod
    def le(*values):
        return [b for v in values for b in ((v & 0xFFFF) & 0xFF, (v & 0xFFFF) >> 8)]

    def test_discharging(self):
        u = ups_status.decode(0x00, 0x03, self.le(0, 0, 0), self.le(15200, -850, 72, 3100, 140, 0),
                              self.le(3800, 3801, 3799, 3800))
        self.assertEqual((u['percent'], u['milliamps'], u['minutes_to_empty'], u['mode']), (72, -850, 140, 'discharging'))
        self.assertAlmostEqual(u['volts'], 15.2)
        self.assertIsNone(u['minutes_to_full'])
        self.assertTrue(u['comms_ok'])

    def test_fast_charging_from_usb(self):
        u = ups_status.decode(0x80 | 0x40 | 0x20 | 0x02, 0x01, self.le(15000, 2000, 30000),
                              self.le(14000, 1200, 30, 1300, 0, 95), self.le(3500, 3500, 3500, 3500))
        self.assertEqual((u['mode'], u['charge_state'], u['minutes_to_full']), ('fast charging', 'constant current', 95))
        self.assertTrue(u['usb_powered'])
        self.assertAlmostEqual(u['usb_watts'], 30.)
        self.assertFalse(u['comms_ok'])


class CombinedDriveTests(unittest.TestCase):
    def setUp(self):
        self.b = Bridge(demo=True, command_interval=.02, steering_response_s=.06)
        self.t = threading.Thread(target=self.b.run, daemon=True)
        self.t.start()
        self.seq, self.n = {}, 0
        time.sleep(.2)

    def tearDown(self):
        self.send('stop')
        self.b.closed.set()
        self.t.join(1)

    def send(self, action, **extra):
        self.n += 1
        apply_drive_command(self.b, dict(action=action, client='unit-test-client', sequence=self.n, **extra), self.seq)

    def arm(self):
        self.send('arm')
        deadline = time.monotonic() + 2
        while self.b.control.state != 'armed' and time.monotonic() < deadline:
            time.sleep(.02)
        self.assertEqual(self.b.control.state, 'armed')

    def test_steer_is_an_allowed_action(self):
        self.assertIn('steer', DRIVE_ACTIONS)

    def test_starts_from_drive_setup_json(self):
        """Same motor/servo setup as the ROS base node: no hand flipping after a restart (2026-12-02)."""
        cfg = json.loads(DRIVE_SETUP.read_text())
        apply_drive_setup(self.b.control)
        s = self.b.control.settings
        self.assertEqual((s['motor1'], s['motor2'], s['front'], s['rear'], s['travel']),
                         (cfg['motor1'], cfg['motor2'], cfg['front'], cfg['rear'], cfg['travel_us']))

    def test_page_setup_payload_applies_all_fields(self):
        payload = dict(motor1=-1, motor2=1, front=-1, rear=1, travel=150, front_center=1510, rear_center=1490)
        self.send('configure', **payload)
        self.assertEqual(self.b.control.settings, payload)

    def test_hold_d_steers_and_center_returns_straight(self):
        self.send('configure', travel=200)
        self.arm()
        for _ in range(12):
            self.send('keys', keys=['d'], power=0, turn=1)
            time.sleep(.05)
        self.assertGreater(self.b.control.steering, .9)
        self.assertEqual(self.b.control.pulses(), [1700, 1300])
        self.send('keys', keys=[], power=0, turn=1)
        self.send('steer', value=0)
        self.assertEqual(self.b.control.pulses(), [1500, 1500])

    def test_snap_mode_holds_fixed_angle_and_release_centers(self):
        # What the page sends in snap mode: W/S only in 'keys' (turn=0), plus 'steer' on A/D change.
        self.send('configure', travel=150)
        self.arm()
        self.send('keys', keys=['w'], power=10, turn=0)
        self.send('steer', value=0.6)          # D held at 60 % steering angle
        for _ in range(6):                     # keys keep flowing while D is held
            self.send('keys', keys=['w'], power=10, turn=0)
            time.sleep(.05)
        self.assertEqual(self.b.control.pulses(), [1590, 1410])
        self.send('steer', value=0)            # D released
        self.send('keys', keys=['w'], power=10, turn=0)
        time.sleep(.1)
        self.assertEqual(self.b.control.pulses(), [1500, 1500])
        self.assertEqual(self.b.control.duty, 10)

    def test_configure_refused_while_armed(self):
        self.arm()
        with self.assertRaises(ValueError):
            self.send('configure', travel=300)
        self.assertEqual(self.b.control.settings['travel'], 25)


class LidarYawTests(unittest.TestCase):
    """Dashboard LiDAR rotation: writes yaw_rad into a copy of lidar_mount.json, keeps the other keys."""
    def setUp(self):
        import tempfile
        self.dir = tempfile.TemporaryDirectory()
        self.cfg = Path(self.dir.name) / 'lidar_mount.json'
        self.cfg.write_text(json.dumps(dict(frame='laser', x_m=.1397, y_m=0., z_m=.1626, upside_down=True,
                                            yaw_rad=None, _notes='keep me')))

    def tearDown(self):
        self.dir.cleanup()

    def test_saves_wrapped_yaw_and_keeps_keys(self):
        self.assertAlmostEqual(set_lidar_yaw({'yaw_deg': 183.}, self.cfg), -177., places=3)
        m = json.loads(self.cfg.read_text())
        self.assertAlmostEqual(m['yaw_rad'], -3.089233, places=5)
        self.assertEqual((m['x_m'], m['upside_down'], m['_notes']), (.1397, True, 'keep me'))

    def test_rejects_bad_values(self):
        for bad in ({}, {'yaw_deg': 'x'}, {'yaw_deg': True}, {'yaw_deg': float('nan')}, {'yaw_deg': 1e4}, None):
            with self.assertRaises(ValueError):
                set_lidar_yaw(bad, self.cfg)
        self.assertIsNone(json.loads(self.cfg.read_text())['yaw_rad'])


if __name__ == '__main__':
    unittest.main()
