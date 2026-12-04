import math
import unittest

from robot_navigation.evader import Evader, _box_corners
from robot_navigation.events import Observation, Track

BLOCK = (3., -4., .3, .41, .20)


class EvaderHide(unittest.TestCase):
    def test_hide_pose_keeps_the_whole_robot_in_one_zone_and_off_the_cover(self):
        for covers in ([BLOCK], [(-2., 3.)], [(4., 4., 0., .81, .41)], []):
            e = Evader(covers)
            fp = _box_corners((*e.hide, e.hide_yaw, *e.car))
            self.assertEqual(len({(p[0] > 0, p[1] > 0) for p in fp}), 1, covers)
            self.assertGreaterEqual(min(min(abs(p[0]), abs(p[1])) for p in fp), .25)
            self.assertLessEqual(abs(e.hide[0]) + abs(e.hide[1]) + .6, e.max_escape)

    def test_accepts_box_and_bare_point_covers(self):
        self.assertNotEqual(Evader([BLOCK]).hide, (3.5, 3.5))
        self.assertNotEqual(Evader([(3., -4.)]).hide, (3.5, 3.5))

    def test_parks_alongside_a_face_beyond_the_inflation_gap(self):
        e = Evader([BLOCK])
        d = math.dist(e.hide, BLOCK[:2])
        self.assertGreaterEqual(d, BLOCK[4] / 2 + e.car[1] / 2 + .2)
        self.assertLess(d, 1.)

    def test_radial_mode_keeps_the_original_hide(self):
        e = Evader([(3., 3.)], hide_mode='radial')
        self.assertAlmostEqual(e.hide[0], 3 + 1 / math.sqrt(2), places=6)
        self.assertAlmostEqual(e.hide_yaw, math.atan2(-e.hide[1], -e.hide[0]))


class EvaderFlee(unittest.TestCase):
    def test_route_goes_around_the_side_away_from_the_hunter(self):
        e = Evader()  # exposed fallback at (3.5, 3.5): safe zone is x < 0, y < 0
        pose = (3.5, 3.5, e.hide_yaw)
        _, below = e.best_route(pose, (3.0, .2))    # Hunter below us: go west first
        _, left = e.best_route(pose, (.2, 3.0))     # Hunter left of us: go south first
        self.assertLess(below[0][0], 0)
        self.assertLess(left[0][1], 0)

    def test_flee_ends_extracted_inside_the_opposite_zone(self):
        e = Evader()
        e.state, e.arrive = 'FLEE', 10.
        self.assertEqual(e.tick(Observation(90, (-.1, -.1, 0.))).result, 'extracted')

    def test_hunter_close_is_discovery_even_in_the_stationary_minute(self):
        e = Evader()
        p = (*e.hide, e.hide_yaw)
        e.tick(Observation(20, p))
        near = Track('hunter', p[0] - 1., p[1] - 1., seen=62)
        self.assertEqual(e.tick(Observation(62, p, tracks=[near])).state, 'FLEE')


if __name__ == '__main__':
    unittest.main()
