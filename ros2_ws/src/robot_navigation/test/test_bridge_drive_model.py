"""E4N realistic clock (2026-12-09): with drive_model_speed the CoppeliaSim bridge turns /cmd_vel speed into what the
car's base_node would drive (robot_hardware.drive_model.DriveModel: 15 % throttle floor, min_speed cut)."""
import json
from pathlib import Path
import unittest

from robot_hardware.drive_model import DriveModel
from robot_navigation.bridge_math import drive_model_command

ROOT = Path(__file__).resolve().parents[4]


def model(surface='grass'):
    cfg = ROOT / 'johnny/config'
    return DriveModel(json.loads((cfg / 'robot_geometry.json').read_text()), json.loads((cfg / 'drive_setup.json').read_text()), surface)


class BridgeDriveModel(unittest.TestCase):
    def test_off_is_unchanged(self):
        self.assertEqual(drive_model_command(None, .08, .01, .2), (.08, .01, .2))

    def test_creep_runs_at_the_throttle_floor(self):
        m = model()
        v, vy, wz = drive_model_command(m, .08, 0., .1)
        self.assertAlmostEqual(v, m.speed_for(m.min_throttle))   # 0.216 m/s on grass
        self.assertGreater(v, .2)
        self.assertAlmostEqual(wz / v, .1 / .08)                  # same curvature
        v, _, _ = drive_model_command(m, -.08, 0., 0.)
        self.assertAlmostEqual(v, -m.speed_for(m.min_throttle))   # reverse too (J5)

    def test_below_min_speed_stops_and_fast_is_unchanged(self):
        m = model()
        self.assertEqual(drive_model_command(m, .03, 0., .1)[0], 0.)
        self.assertEqual(drive_model_command(m, 0., 0., .3), (0., 0., .3))
        self.assertAlmostEqual(drive_model_command(m, 1.0, 0., 0.)[0], 1.0, places=6)


if __name__ == '__main__':
    unittest.main()
