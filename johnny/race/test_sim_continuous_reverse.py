"""Offline simulation-policy tests; no simulator, ROS or hardware connection."""
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
for package in ('robot_navigation', 'robot_description'):
    sys.path.insert(0, str(ROOT/'ros2_ws/src'/package))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_continuous_reverse import ContinuousRace
from robot_description.camera_geometry import load_cameras


class ContinuousReverseTests(unittest.TestCase):
    def setUp(self):
        geometry = json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
        cameras = load_cameras(ROOT/'johnny/config/camera_geometry.json',
                               ROOT/'simulation/coppeliasim/config/camera_mounts.json')
        self.race = ContinuousRace(geometry, cameras, 6., tape_distance_bias_m=0.)
        def lane(camera, stamp):
            return dict(stamp=stamp, camera=camera, lateral_offset_m=0., heading_err_rad=0.,
                        lane_width_m=1.524, confidence=1., tape_distance_m=None)
        self.race.wheel_input(1., 0., 0., 1.)
        for camera in ('front', 'rear'):
            self.race.lane_input(lane(camera, 1.), 1., 1.)
        self.assertTrue(self.race.start(1., 1.)[0])
        self.race.state = 'UPHILL'
        self.race.planes['front'] = 6.025
        self.race.wheel_input(1.04, 1.67, 0., 1.04)
        for camera in ('front', 'rear'):
            self.race.lane_input(lane(camera, 1.04), 1.04, 1.04)

    def test_continues_through_baseline_coast_trigger(self):
        self.race.s = 5.9
        cmd = self.race.tick(1.04, 1.04)
        self.assertEqual((cmd.state, cmd.vx), ('UPHILL', 1.67))

    def test_crossing_requests_reverse_without_zero_command_or_dwell(self):
        self.race.s = 6.1
        cmd = self.race.tick(1.04, 1.04)
        self.assertEqual((cmd.state, cmd.mode, cmd.vx), ('RETURN', 'rear', -1.67))
        self.assertGreater(self.race.wheel['vx'], 1.)

    def test_missing_rear_lane_stops_at_crossing(self):
        self.race.s = 6.1
        self.race.lanes.pop('rear')
        self.assertEqual(self.race.tick(1.04, 1.04).vx, 0.)

    def test_stale_feedback_stops(self):
        self.race.s = 6.1
        cmd = self.race.tick(1.4, 1.4)
        self.assertEqual((cmd.vx, cmd.wz), (0., 0.))


if __name__ == '__main__':
    unittest.main()
