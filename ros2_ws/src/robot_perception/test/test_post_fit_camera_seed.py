"""post_fit.PostLocalizer camera seed (2026-12-11): a failed LiDAR fit is retried around the front camera's post tag.
J45 04:06: the car was 17 deg crooked, the map said ~4 deg, the +-12 deg search never fit -> no dock. No ROS.
Run: python -m pytest -q test/test_post_fit_camera_seed.py"""
import math
import random
import unittest

from test_post_fit import NOSE, POST, POSTS, in_front
from robot_perception.post_fit import PostLocalizer, compose, invert, post_boxes, post_pose, simulate_scan, wrap

BOXES = [b for p in POSTS for b in post_boxes(p)]


def cam_tag(car, post, dist_scale=1., bearing_err=0.):
    """The back-wall centre in the car frame as the camera reports it (range scaled, bearing offset)."""
    x, y, _ = compose(invert(car), compose(post_pose(post), (post['pocket_depth_m'], 0., 0.)))
    r, b = math.hypot(x, y) * dist_scale, math.atan2(y, x) + bearing_err
    return (r * math.cos(b), r * math.sin(b))


def run(loc, car, scans=10, tag=None, seed=11):
    rng = random.Random(seed)
    tags = {}
    for i in range(scans):
        t = .1 * i
        if tag is not None:
            loc.camera_tags = (t, [tag])
        ang, rng_ = simulate_scan(car, BOXES, rng)
        tags = loc.update(t, (0., 0., 0.), ang, rng_)
    return tags


class CameraSeed(unittest.TestCase):
    def crooked(self, yaw_deg=17., dist=1.0):
        car = in_front(POST, dist, .05, math.radians(yaw_deg))      # truly crooked
        believed = in_front(POST, dist, .05, 0.)                    # the map thinks it is straight
        return car, believed

    def test_without_camera_a_17_deg_crooked_car_never_fits(self):
        car, believed = self.crooked()
        loc = PostLocalizer(POSTS, start_correction=believed, nose_offset=NOSE)
        self.assertNotIn(POST['id'], run(loc, car))
        self.assertEqual(loc.correction, tuple(believed))

    def test_camera_tag_recovers_it(self):
        for scale, berr in ((1., 0.), (1.1, 0.), (.9, math.radians(2))):   # +-10 % camera range, 2 deg bearing
            car, believed = self.crooked()
            loc = PostLocalizer(POSTS, start_correction=believed, nose_offset=NOSE)
            tags = run(loc, car, tag=cam_tag(car, POST, scale, berr))
            est = loc.map_pose((0., 0., 0.))
            self.assertIn(POST['id'], tags, (scale, berr, dict(loc.camera_seeded)))
            self.assertLess(math.hypot(est[0] - car[0], est[1] - car[1]), .05, (scale, est, car))
            self.assertLess(abs(wrap(est[2] - car[2])), math.radians(2), (scale, est, car))
            self.assertGreater(loc.camera_seeded['fit'], 0)

    def test_stale_or_far_camera_tags_are_ignored(self):
        car, believed = self.crooked()
        loc = PostLocalizer(POSTS, start_correction=believed, nose_offset=NOSE)
        loc.camera_tags = (-5., [cam_tag(car, POST)])           # 5 s old
        rng = random.Random(3)
        for i in range(5):
            ang, rng_ = simulate_scan(car, BOXES, rng)
            loc.update(.1 * i, (0., 0., 0.), ang, rng_)
        self.assertEqual(loc.camera_seeded['tried'], 0)
        tx, ty = cam_tag(car, POST)
        loc2 = PostLocalizer(POSTS, start_correction=believed, nose_offset=NOSE)
        self.assertNotIn(POST['id'], run(loc2, car, scans=5, tag=(tx + 2., ty)))   # 2 m off: not this post
        self.assertEqual(loc2.camera_seeded['tried'], 0)

    def test_a_wrong_camera_tag_does_not_move_a_good_map(self):
        car = in_front(POST, 1.0, .05, .1)
        loc = PostLocalizer(POSTS, start_correction=car, nose_offset=NOSE)
        tx, ty = cam_tag(car, POST)
        run(loc, car, tag=(tx + .5, ty - .4))                     # the normal fit works, so the seed is never used
        est = loc.map_pose((0., 0., 0.))
        self.assertLess(math.hypot(est[0] - car[0], est[1] - car[1]), .03)
        self.assertEqual(loc.camera_seeded['tried'], 0)

    def test_default_off_changes_nothing(self):
        car, believed = self.crooked(8.)
        a = PostLocalizer(POSTS, start_correction=believed, nose_offset=NOSE)
        b = PostLocalizer(POSTS, start_correction=believed, nose_offset=NOSE)
        run(a, car)
        run(b, car)
        self.assertEqual(a.correction, b.correction)
        self.assertIsNone(a.camera_tags)


if __name__ == '__main__':
    unittest.main()
