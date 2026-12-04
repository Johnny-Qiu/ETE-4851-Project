import math
import unittest

from robot_navigation.evader import Evader, _box_corners, _seg_hits_box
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

    def test_prefers_the_block_whose_long_face_points_at_the_spawn(self):
        ray = math.atan2(-4., 3.)
        end_on = (3., -4., ray, .41, .20)                  # 8 in end toward the origin
        face_on = (-4., 3., math.atan2(3., -4.) + math.pi / 2, .41, .20)  # 16 in face toward the origin
        self.assertLess(Evader([end_on], spawn_views=((0., 0.),)).hidden, .9)
        e = Evader([end_on, face_on], spawn_views=((0., 0.),))
        self.assertLess(math.dist(e.hide, face_on[:2]), 1.)
        self.assertGreaterEqual(e.hidden_fraction(*e.hide, e.hide_yaw, views=((0., 0.),)), .99)

    def test_hide_is_reachable_and_clear_of_the_block(self):
        e = Evader([BLOCK])
        self.assertTrue(e.approach_clear(*e.hide, e.hide_yaw))
        self.assertTrue(e._clear_of_covers(*e.hide, e.hide_yaw, e.hide_gap - 1e-6))

    def test_scan_finds_blocks_then_deploys_behind_one(self):
        e = Evader()  # nothing known up front
        blk = Track('block7', 3., -4., seen=0., yaw=math.atan2(-4., 3.) + math.pi / 2, length=.41, width=.20,
                    grey_block=True)
        self.assertEqual(e.tick(Observation(0., (0., 0., 0.), tracks=[blk])).state, 'SCAN')
        d = e.tick(Observation(1.05, (0., 0., 0.), tracks=[blk]))
        self.assertEqual(d.state, 'DEPLOY')
        self.assertLess(math.dist(e.hide, blk.xy), 1.)
        self.assertGreaterEqual(e.hidden_fraction(*e.hide, e.hide_yaw, views=((0., 0.),)), .99)  # from the spawn

    def test_flee_backs_out_of_a_nose_in_hide(self):
        e = Evader([BLOCK])
        p = (*e.hide, e.hide_yaw)
        e.tick(Observation(10., p))
        d = e.tick(Observation(70.1, p))  # minute over, Hunter unseen: leave
        self.assertEqual(d.state, 'FLEE_BACKOUT')
        self.assertLess(d.velocity[0], 0)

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



class EvaderV4(unittest.TestCase):
    FACE = (-3., -4., math.atan2(-4., -3.) + math.pi / 2, .41, .20)  # 16 in face toward the origin

    def test_escape_route_keeps_away_from_the_hunter_and_clear_of_cover(self):
        e = Evader([self.FACE])
        pose = (*e.hide, e.hide_yaw)
        hunter = (0., -2.5)
        cost, route = e.plan_escape(pose, hunter)
        self.assertTrue(route)
        pts, prev = [], pose[:2]
        for q in route:
            pts += [(prev[0] + f / 10 * (q[0] - prev[0]), prev[1] + f / 10 * (q[1] - prev[1])) for f in range(11)]
            prev = q
        sx, sy = e.home
        self.assertLess(route[-1][0] * sx, 0)
        self.assertLess(route[-1][1] * sy, 0)
        self.assertGreater(min(math.dist(p, hunter) for p in pts), 1.)
        self.assertFalse(any(_seg_hits_box(a, b, self.FACE) for a, b in zip(pts, pts[1:])))

    def test_backout_steers_the_nose_toward_the_route(self):
        e = Evader([self.FACE])
        p = (*e.hide, e.hide_yaw)
        e.tick(Observation(10., p))
        d = e.tick(Observation(70.1, p))
        self.assertEqual(d.state, 'FLEE_BACKOUT')
        want = math.atan2(e.route[0][1] - p[1], e.route[0][0] - p[0])
        err = math.atan2(math.sin(want - p[2]), math.cos(want - p[2]))
        self.assertLess(d.velocity[0], 0)
        self.assertGreater(d.velocity[1] * err, 0)  # yaw rate turns the nose toward the route

    def test_discovered_after_0_3_s_of_approach_within_8_m_only(self):
        for start, expect in ((6., 'FLEE'), (9.5, 'HIDE')):
            e = Evader()
            p = (*e.hide, e.hide_yaw)
            e.tick(Observation(20., p))
            ux, uy = -math.cos(math.atan2(p[1], p[0])), -math.sin(math.atan2(p[1], p[0]))
            def hunter(t, d):
                return Track('hunter', p[0] + ux * d, p[1] + uy * d, vx=-ux, vy=-uy, seen=t, moving_for=1)
            e.tick(Observation(63., p, tracks=[hunter(63., start)]))
            d = e.tick(Observation(63.35, p, tracks=[hunter(63.35, start - .35)]))
            self.assertTrue(d.state.startswith(expect), (start, d.state))


if __name__ == '__main__':
    unittest.main()
