"""Dashboard heading hold on the Bridge's demo board (no hardware). Run: python test_heading_hold_bridge.py"""
import sys
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'Updated Files' / 'wasd_demo'))
sys.path.insert(0, str(HERE))
from dashboard import Bridge  # noqa: E402
from heading_hold_bridge import make_hold_bridge  # noqa: E402

HoldBridge = make_hold_bridge(Bridge)
LINE = 'H={h} VALID=1 ERR=000 DRIVE=1 FW=9 E1=00000 E2=00000 ARM={arm} D1=+000.0 D2=+000.0 CMDERR=000'


def armed_bridge():
    b = HoldBridge(demo=True)
    c = b.control
    c.next_frame()
    b.receive(LINE.format(h='+090.0', arm=0), time.monotonic())
    b.command(dict(action='arm', client='test-client'))
    c.next_frame()
    b.receive(LINE.format(h='+090.0', arm=1), time.monotonic())
    assert c.state == 'armed', c.state
    return b


def drive(b, keys, headings, speed=1.0):
    """Hold keys while the heading (deg, clockwise +) follows `headings`; returns the last steering."""
    b.held_keys = list(keys)
    counts = [s * speed * b.cpm for s in b.encoder_signs]  # forward counts per encoder (drive_setup.json signs)
    for h in headings:
        b.fields = dict(H=f'{h:+06.1f}', VALID='1', ERR='000')
        b.encoder.rates = list(counts)
        b.advance_steering(time.monotonic())
        time.sleep(0.001)
    return b.control.steering


class HeadingHoldBridge(unittest.TestCase):
    def test_off_by_default(self):
        b = armed_bridge()
        self.assertEqual(drive(b, 'w', [90, 85, 80]), 0)
        self.assertFalse(b.snapshot()['heading_hold']['enabled'])

    def test_drift_left_is_corrected_right(self):
        b = armed_bridge()
        b.command(dict(action='hold', value=True))
        steer = drive(b, 'w', [90, 89, 88, 87, 86])   # heading decreasing = car drifting LEFT
        self.assertGreater(steer, 0)                    # +steering = D = right
        self.assertTrue(b.snapshot()['heading_hold']['active'])
        self.assertAlmostEqual(b.snapshot()['heading_hold']['target_deg'], 90.0)

    def test_drift_right_is_corrected_left(self):
        b = armed_bridge()
        b.command(dict(action='hold', value=True))
        self.assertLess(drive(b, 'w', [90, 91, 92, 93]), 0)

    def test_steering_keys_and_release_end_the_hold(self):
        b = armed_bridge()
        b.command(dict(action='hold', value=True))
        drive(b, 'w', [90, 88, 86])
        b.command(dict(action='steer', client='test-client', value=-0.5))  # A pressed: snap steering wins
        self.assertEqual(drive(b, 'wa', [86, 84]), -0.5)
        self.assertFalse(b.hold_active)
        b.command(dict(action='steer', client='test-client', value=0))
        drive(b, 'w', [84, 83])
        self.assertTrue(b.hold_active)
        self.assertEqual(drive(b, '', [83]), 0)          # W released -> back to snap centre
        self.assertFalse(b.hold_active)

    def test_correction_is_small_and_needs_speed(self):
        b = armed_bridge()
        b.command(dict(action='hold', value=True))
        steer = drive(b, 'w', [90, 60, 30])              # huge error: still at most 5 deg of the 15.84 deg lock
        self.assertLessEqual(abs(steer), 5 / 15.84 + 1e-9)
        b2 = armed_bridge()
        b2.command(dict(action='hold', value=True))
        self.assertEqual(drive(b2, 'w', [90, 80], speed=0.05), 0)  # too slow: no hold

    def test_bad_value_rejected(self):
        b = armed_bridge()
        with self.assertRaises(ValueError):
            b.command(dict(action='hold', value='yes'))


if __name__ == '__main__':
    unittest.main()
