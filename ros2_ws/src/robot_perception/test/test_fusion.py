"""Offline tests for the LiDAR + camera opponent fusion (no ROS). Run: python test/test_fusion.py"""
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_perception.fusion import OpponentFusion  # noqa: E402

POSE = (0., 0., 0.)   # our car at the origin facing +x


def lidar(x, y, t, tid='t1', **kw):
    return dict(id=tid, x=x, y=y, seen=t, vx=kw.get('vx', 0.), vy=kw.get('vy', 0.), known_post=kw.get('known_post', False),
                grey_block=kw.get('grey_block', False))


def camera(x, y, t, rng=None, rear=False, k=.01):
    """Detection of a target at (x, y) from POSE's front (or rear) lens, with range noise 0.05 + k r^2."""
    lens_x, cam_yaw = (-.11, math.pi) if rear else (.17, 0.)
    r = math.hypot(x - lens_x, y)
    sr = .05 + k * r * r
    noise = rng.gauss(0, sr) if rng else 0.
    b = math.remainder(math.atan2(y, x - lens_x) - cam_yaw, 2 * math.pi)
    return dict(t=t, lens_x=lens_x, cam_yaw=cam_yaw, bearing=b, range_m=r + noise, sigma_r=sr, sigma_b=.01)


class FusionTest(unittest.TestCase):
    def test_lidar_only_tracks_and_velocity(self):
        f = OpponentFusion()
        out = None
        for i in range(30):
            t = i * .1
            out = f.update(t, POSE, [lidar(5. + .5 * t, 1., t)])
        self.assertAlmostEqual(out['x'], 5. + .5 * 2.9, delta=.05)
        self.assertAlmostEqual(out['vx'], .5, delta=.1)
        self.assertEqual(out['source'], 'lidar')

    def test_map_tracks_are_not_the_opponent(self):
        f = OpponentFusion()
        self.assertIsNone(f.update(0., POSE, [lidar(3., 0., 0., known_post=True), lidar(4., 1., 0., 't2', grey_block=True)]))

    def test_camera_only_keeps_bearing_with_wide_range(self):
        rng = random.Random(1)
        f = OpponentFusion()
        out = None
        for i in range(40):
            out = f.update(i * .2, POSE, [], [camera(7., 2., i * .2, rng)])
        self.assertEqual(out['source'], 'camera')
        b = math.atan2(out['y'], out['x'] - .17)
        self.assertAlmostEqual(b, math.atan2(2., 7. - .17), delta=.03)
        self.assertLess(math.hypot(out['x'] - 7., out['y'] - 2.), 1.)
        self.assertGreater(out['sigma_m'], .1)

    def test_both_sensors_fuse_and_confirm(self):
        rng = random.Random(2)
        f = OpponentFusion()
        out = None
        for i in range(20):
            t = i * .1
            out = f.update(t, POSE, [lidar(4., -1., t)], [camera(4., -1., t, rng)] if i % 2 else [])
        self.assertEqual(out['source'], 'both')
        self.assertTrue(f.confirmed)
        self.assertLess(math.hypot(out['x'] - 4., out['y'] + 1.), .06)

    def test_camera_picks_which_lidar_blob(self):
        f = OpponentFusion()
        f.update(0., POSE, [lidar(3., 2., 0., 'a'), lidar(3., -2., 0., 'b')], [camera(3., -2., 0.)])
        self.assertEqual(f.lidar_id, 'b')

    def test_rear_camera_follows_a_chaser_behind(self):
        f = OpponentFusion()
        out = None
        for i in range(25):
            t = i * .2
            out = f.update(t, POSE, [], [camera(-2. - .1 * t, .5, t, rear=True)])
        self.assertLess(out['x'], -2.)
        self.assertAlmostEqual(out['y'], .5, delta=.2)

    def test_camera_outlier_does_not_move_a_lidar_track(self):
        f = OpponentFusion()
        for i in range(10):
            f.update(i * .1, POSE, [lidar(4., 0., i * .1)])
        out = f.update(1., POSE, [lidar(4., 0., 1.)], [camera(4., 3., 1.)])
        self.assertLess(abs(out['y']), .1)

    def test_stale_estimate_is_dropped(self):
        f = OpponentFusion()
        f.update(0., POSE, [lidar(4., 0., 0.)])
        self.assertIsNotNone(f.output(.2))
        self.assertIsNone(f.output(.5))


if __name__ == '__main__':
    unittest.main()
