"""Offline tests for the camera gate (which camera robot boxes the event code may believe). Run: python -m pytest test"""
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_perception.camera_gate import CameraGate, box_gap, box_from_post, crossing, ray_box_entry  # noqa: E402

# One block 4 m ahead of the origin, long side across our line of sight (16 x 8 in).
BLOCK = (4.0, 0.0, math.pi / 2, 0.4064, 0.2032)


def det(pose, target, t, sigma_r=.4, noise=0.):
    """Camera detection of a point target from the front camera (lens 0.2 m ahead) at pose."""
    x, y, yaw = pose
    lens = (x + .2 * math.cos(yaw), y + .2 * math.sin(yaw))
    b = math.atan2(target[1] - lens[1], target[0] - lens[0]) - yaw + noise
    return dict(t=t, bearing=b, range_m=math.hypot(target[0] - lens[0], target[1] - lens[1]), sigma_r=sigma_r,
                sigma_b=.01, lens_x=.2, cam_yaw=0.)


class Geometry(unittest.TestCase):
    def test_ray_box_and_crossing(self):
        self.assertAlmostEqual(ray_box_entry((0., 0.), (1., 0.), BLOCK), 4 - .1016, places=6)
        self.assertIsNone(ray_box_entry((0., 0.), (0., 1.), BLOCK))
        self.assertIsNone(ray_box_entry((5., 0.), (1., 0.), BLOCK))       # block behind the ray
        rays = [((0., y), (lambda d: (d[0] / math.hypot(*d), d[1] / math.hypot(*d)))((5. - 0., 1. - y)))
                for y in (-1., 0., 1.)]
        p, miss, cond = crossing(rays)
        self.assertAlmostEqual(p[0], 5., places=6)
        self.assertAlmostEqual(p[1], 1., places=6)
        self.assertLess(miss, 1e-9)
        self.assertIsNone(crossing([((0., 0.), (1., 0.)), ((0., 1.), (1., 0.))]))  # parallel: no crossing

    def test_post_box(self):
        post = dict(center=[7.76, 7.76], outward=[.7071, .7071], width_m=.812, depth_m=.406)
        box = box_from_post(post)
        self.assertLess(box_gap((7.76 + .2, 7.76 - .2), box), 1e-6)      # along the wide side: inside
        self.assertGreater(box_gap((7.76 + .3, 7.76 + .3), box), .1)     # along the outward axis: outside


class Gate(unittest.TestCase):
    def test_open_line_of_sight_without_lidar_is_dropped(self):
        g = CameraGate([BLOCK])
        out = []
        for k in range(10):                                              # a "robot" 5 m out at 30 deg: no block between
            out = g.update(k * .2, (0., 0., 0.), [], [det((0., 0., 0.), (4.3, 2.5), k * .2)])
        self.assertEqual(out, [])
        self.assertEqual(g.counts['open_dropped'], 10)

    def test_lidar_confirmed_adds_nothing(self):
        g = CameraGate([BLOCK])
        lid = [dict(id='t1', x=4.3, y=2.5, seen=0.)]
        self.assertEqual(g.update(0., (0., 0., 0.), lid, [det((0., 0., 0.), (4.3, 2.5), 0.)]), [])
        self.assertEqual(g.counts['lidar'], 1)

    def test_behind_block_needs_two_consistent_frames(self):
        g = CameraGate([BLOCK])
        target = (4.5, 0.05)
        self.assertEqual(g.update(0., (0., 0., 0.), [], [det((0., 0., 0.), target, 0.)]), [])
        out = g.update(.2, (0., 0., 0.), [], [det((0., 0., 0.), target, .2)])
        self.assertEqual([t['id'] for t in out], ['cam_occluded'])
        self.assertGreaterEqual(box_gap((out[0]['x'], out[0]['y']), BLOCK), .25 - 1e-6)  # off the block face
        self.assertEqual(g.update(2., (0., 0., 0.), [], []), [])                          # held hold_s, then gone

    def test_stationary_robot_behind_block_is_triangulated(self):
        g = CameraGate([BLOCK])
        target = (4.45, 0.1)
        rnd = random.Random(1)
        out = []
        for k in range(15):                                              # drive sideways past at 0.5 m/s
            t = k * .2
            pose = (0., -0.6 + .1 * k, 0.)
            # top-of-box range is noisy (+-0.4 m); the bearing is good (0.3 deg)
            d = det(pose, target, t, noise=rnd.gauss(0, .005))
            d['range_m'] += rnd.gauss(0, .4)
            out = g.update(t, pose, [], [d])
        hidden = [o for o in out if o['id'].startswith('cam_hidden')]
        self.assertEqual(len(hidden), 1)
        self.assertLess(math.hypot(hidden[0]['x'] - target[0], hidden[0]['y'] - target[1]), .3)

    def test_far_background_and_walking_person_not_hidden(self):
        # a tree 40 m out straight behind the block: bearings near parallel -> not behind the block
        g = CameraGate([BLOCK])
        out = []
        for k in range(15):
            pose = (0., -0.3 + .04 * k, 0.)
            out = g.update(k * .2, pose, [], [det(pose, (44., 0.), k * .2)])
        self.assertFalse([o for o in out if o['id'].startswith('cam_hidden')])
        # a person walking across behind the block while we stand still: no baseline -> not hidden
        g = CameraGate([BLOCK])
        for k in range(15):
            out = g.update(k * .2, (0., 0., 0.), [], [det((0., 0., 0.), (6., -.5 + .07 * k), k * .2)])
        self.assertFalse([o for o in out if o['id'].startswith('cam_hidden')])


class Rules(unittest.TestCase):
    """Johnny 2026-12-09 22:00: far = medium, outside the play area ignored, two robots = LiDAR only."""
    def test_beyond_lidar_range_is_medium_track(self):
        g = CameraGate([BLOCK], lidar_range_m=8.)
        out = []
        for k in range(2):
            out = g.update(k * .2, (0., 0., 0.), [], [det((0., 0., 0.), (11., 3.), k * .2)])
        self.assertEqual([o['id'] for o in out], ['cam_far'])
        g = CameraGate([BLOCK], lidar_range_m=12.)                        # same box inside a 12 m LiDAR: dropped
        for k in range(2):
            out = g.update(k * .2, (0., 0., 0.), [], [det((0., 0., 0.), (11., 3.), k * .2)])
        self.assertEqual(out, [])

    def test_outside_play_area_ignored(self):
        g = CameraGate([BLOCK])
        for k in range(3):
            out = g.update(k * .2, (10., 0., 0.), [], [det((10., 0., 0.), (17., 0.), k * .2)])   # 1.8 m past the edge
        self.assertEqual(out, [])
        self.assertEqual(g.counts['outside'], 3)

    def test_two_robots_drop_camera_tracks(self):
        g = CameraGate([BLOCK])
        target = (4.5, 0.05)
        g.update(0., (0., 0., 0.), [], [det((0., 0., 0.), target, 0.)])
        out = g.update(.2, (0., 0., 0.), [], [det((0., 0., 0.), target, .2)])
        self.assertEqual([o['id'] for o in out], ['cam_occluded'])
        out = g.update(.4, (0., 0., 0.), [], [det((0., 0., 0.), target, .4), det((0., 0., 0.), (11., -4.), .4)])
        self.assertEqual(out, [])                                         # a second robot in the field: low
        self.assertEqual(g.counts['two_robots'], 1)
        out = g.update(1.0, (0., 0., 0.), [], [det((0., 0., 0.), target, 1.0)])
        self.assertEqual(out, [])                                         # still inside ambiguous_s
        for t in (1.6, 1.8):
            out = g.update(t, (0., 0., 0.), [], [det((0., 0., 0.), target, t)])
        self.assertEqual([o['id'] for o in out], ['cam_occluded'])         # one robot again


class PiRate(unittest.TestCase):
    def test_one_hz_detector_still_confirms(self):
        """The Pi detector runs at ~1 Hz: two frames 1 s apart must confirm (0.5 s never did, 1b6826e)."""
        g = CameraGate([BLOCK])
        g.update(0., (0., 0., 0.), [], [det((0., 0., 0.), (4.5, 0.05), 0.)])
        out = g.update(1., (0., 0., 0.), [], [det((0., 0., 0.), (4.5, 0.05), 1.)])
        self.assertEqual([o['id'] for o in out], ['cam_occluded'])
        g = CameraGate([BLOCK])
        for t in (0., 1.):
            out = g.update(t, (0., 0., 0.), [], [det((0., 0., 0.), (11., 3.), t)])
        self.assertEqual([o['id'] for o in out], ['cam_far'])


if __name__ == '__main__':
    unittest.main()
