"""post_fit.py (Event 4 docking without tags): fit the U-post outline to a LiDAR scan. No ROS.
Run: python -m pytest -q test/test_post_fit.py"""
import json
import math
import random
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
sys.path.insert(0, str(HERE.parents[2] / 'robot_navigation'))
from robot_perception.post_fit import (PostLocalizer, compose, fit_post, invert, post_boxes, post_pose,  # noqa: E402
                                       simulate_scan, tag_fields, wrap)

POSTS = json.loads((HERE.parents[2] / 'robot_navigation' / 'config' / 'event_posts.json').read_text())
POST = POSTS[0]
NOSE = .17


def in_front(post, dist, lateral=0., yaw_err=0.):
    """Car map pose `dist` m outside the opening on the pocket centreline (+ lateral), facing in (+ yaw_err)."""
    nx, ny = post['outward']
    ox, oy = post['opening']
    return (ox + nx * dist - ny * lateral, oy + ny * dist + nx * lateral, wrap(post['yaw'] + yaw_err))


class FitPost(unittest.TestCase):
    def test_recovers_the_post_pose_from_a_noisy_scan_and_an_offset_prior(self):
        rng = random.Random(1)
        boxes = post_boxes(POST)
        for dist, lat, yerr in ((1.2, 0., 0.), (.8, .1, .15), (2.5, -.4, -.3), (.5, .05, .05)):
            car = in_front(POST, dist, lat, yerr)
            truth = compose(invert(car), post_pose(POST))          # post in the car frame
            prior = compose(truth, (.25, -.2, math.radians(8)))    # odometry 0.3 m / 8 deg off
            ang, rng_ = simulate_scan(car, boxes, rng)
            fit = fit_post(ang, rng_, prior, POST)
            self.assertIsNotNone(fit)
            self.assertTrue(fit.good(), (dist, fit))
            self.assertLess(math.hypot(fit.pose[0] - truth[0], fit.pose[1] - truth[1]), .02, (dist, fit))
            self.assertLess(abs(wrap(fit.pose[2] - truth[2])), math.radians(1.5), (dist, fit))

    def test_no_post_in_view_is_no_fit(self):
        car = in_front(POST, 1.2)
        truth = compose(invert(car), post_pose(POST))
        ang, rng_ = simulate_scan(car, [], random.Random(2))           # empty field
        fit = fit_post(ang, rng_, truth, POST)
        self.assertTrue(fit is None or not fit.good(), fit)


class Tags(unittest.TestCase):
    def test_tag_fields_match_the_simulation_oracle(self):
        from robot_navigation.simulation_fixtures import oracle_tags
        for dist, lat, yerr in ((1., 0., 0.), (.6, .08, .1), (1.3, -.15, -.2)):
            car = in_front(POST, dist, lat, yerr)
            want = oracle_tags(car, 0., [POST], nose_offset=NOSE, lidar_x=.1397, hfov_rad=math.radians(72),
                               max_range_m=3., front_range=None)[POST['id']]
            got = tag_fields(car, POST, NOSE)
            for k in ('back_wall_distance_m', 'lateral_m', 'yaw_error_rad'):
                self.assertAlmostEqual(got[k], want[k], places=9, msg=k)

    def test_localizer_corrects_odometry_drift_near_a_post_and_reports_tags(self):
        car = in_front(POST, 1.0, .05, .1)
        wrong = compose(car, (.3, -.2, math.radians(6)))    # where drifting odometry puts us
        odom = (0., 0., 0.)                                  # the car has not moved since the start
        loc = PostLocalizer(POSTS, start_correction=wrong, nose_offset=NOSE, gain=.5)
        rng = random.Random(3)
        boxes = [b for p in POSTS for b in post_boxes(p)]
        tags = {}
        for i in range(12):
            ang, rng_ = simulate_scan(car, boxes, rng)
            tags = loc.update(.1 * i, odom, ang, rng_)
        est = loc.map_pose(odom)
        self.assertLess(math.hypot(est[0] - car[0], est[1] - car[1]), .03, est)
        self.assertLess(abs(wrap(est[2] - car[2])), math.radians(1.5), est)
        self.assertIn(POST['id'], tags)
        want = tag_fields(car, POST, NOSE)
        self.assertAlmostEqual(tags[POST['id']]['back_wall_distance_m'], want['back_wall_distance_m'], delta=.03)
        self.assertAlmostEqual(tags[POST['id']]['lateral_m'], want['lateral_m'], delta=.03)
        self.assertTrue(tags[POST['id']]['lidar_clear'])

    def test_drift_after_a_long_drive_is_still_corrected(self):
        """trader2d realcar.py 2026-12-08: ~15 m between posts, odometry 0.9 m / 10 deg off on arrival. The fixed
        +-0.5 m window / 0.6 m jump limit rejected every fit from then on; the window now grows with travel."""
        car = in_front(POST, 1.0)
        boxes = [b for p in POSTS for b in post_boxes(p)]
        for travelled, expect_fixed in ((0., False), (15., True)):
            wrong = compose(car, (.6, -.6, math.radians(10)))
            loc = PostLocalizer(POSTS, start_correction=wrong, nose_offset=NOSE)
            if travelled:                                         # odometry drove 15 m before reaching this post
                loc.update(-1., (-travelled, 0., 0.), [], [])   # no post near: only the travel counts
                loc.correction = tuple(wrong)                       # so map_pose(odom 0) = the drifted pose
            rng = random.Random(6)
            for i in range(8):
                ang, rng_ = simulate_scan(car, boxes, rng)
                loc.update(.1 * i, (0., 0., 0.), ang, rng_)
            est = loc.map_pose((0., 0., 0.))
            err = math.hypot(est[0] - car[0], est[1] - car[1])
            self.assertEqual(err < .05, expect_fixed, (travelled, err))

    def test_a_jump_beyond_the_limit_is_rejected(self):
        car = in_front(POST, 1.0)
        wrong = compose(car, (1.0, 0., 0.))                  # 1 m off: beyond max_jump_m 0.6
        loc = PostLocalizer(POSTS, start_correction=wrong, nose_offset=NOSE)
        ang, rng_ = simulate_scan(car, [b for p in POSTS for b in post_boxes(p)], random.Random(4))
        loc.update(0., (0., 0., 0.), ang, rng_)
        self.assertEqual(loc.correction, tuple(wrong))


if __name__ == '__main__':
    unittest.main()
