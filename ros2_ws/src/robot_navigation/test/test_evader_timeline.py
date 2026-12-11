"""Evader profile 'johnny' (leave_mode 'timeline', Johnny 2026-12-11 12:55): random open hide at once, stationary for the
full minute, dodge only within the start quadrant until 2:00, then run for the diagonal zone; never past the border."""
import math
import unittest

from robot_navigation.event_common import BOUND, Observation, Track, zone
from robot_navigation.evader import EVADER_PROFILES, Evader


def hidden(seed=1):
    e = Evader([], **dict(EVADER_PROFILES['johnny'], hide_seed=seed))
    pose = (*e.hide, e.hide_yaw)
    e.tick(Observation(20., pose))
    assert e.state == 'HIDE', e.state
    return e, pose


def robot_at(xy, now, vx=0., vy=0.):
    return Track('r', xy[0], xy[1], vx=vx, vy=vy, seen=now, moving_for=2.)


class Timeline(unittest.TestCase):
    def test_no_start_scan_moves_at_once(self):
        e = Evader([], **dict(EVADER_PROFILES['johnny'], hide_seed=1))
        d = e.tick(Observation(0., (0., 0., 0.)))
        self.assertNotEqual(d.state, 'SCAN')

    def test_hide_is_open_and_inside_the_border(self):
        for seed in range(6):
            e, pose = hidden(seed)
            self.assertTrue(12. <= math.hypot(*pose[:2]) <= 13.5)
            self.assertLess(max(abs(pose[0]), abs(pose[1])), BOUND - .5)

    def test_stationary_minute_even_with_a_robot_right_there(self):
        e, pose = hidden()
        for t in (30., 60., 75.):           # arrived at 20 s: still until 80 s
            d = e.tick(Observation(t, pose, tracks=[robot_at((pose[0] + 1., pose[1]), t, vx=-.5)]))
            self.assertEqual((d.state, d.velocity), ('HIDE', (0., 0.)))

    def test_after_the_minute_holds_still_when_nobody_is_near(self):
        e, pose = hidden()
        d = e.tick(Observation(90., pose))
        self.assertEqual((d.state, d.velocity), ('HIDE', (0., 0.)))

    def test_dodges_inside_its_own_quadrant_before_2_00(self):
        e, pose = hidden()
        home = zone(pose)
        r = (pose[0] * .9, pose[1] * .9)    # a robot 1.3 m toward the centre
        d = e.tick(Observation(95., pose, tracks=[robot_at(r, 95.)]))
        self.assertEqual(d.state, 'DODGE')
        gx, gy = d.goal[:2]
        self.assertEqual(zone((gx, gy)), home)
        self.assertGreaterEqual(min(abs(gx), abs(gy)), 1. - 1e-9)
        self.assertLessEqual(max(abs(gx), abs(gy)), BOUND - 1. + 1e-9)
        self.assertGreater(math.dist((gx, gy), r), math.dist(pose[:2], r))

    def test_cornered_at_the_border_still_dodges_inside(self):
        e, pose = hidden()
        sx, sy = zone(pose)
        corner = (sx * (BOUND - 1.2), sy * (BOUND - 1.2), 0.)
        r = (sx * (BOUND - 3.), sy * (BOUND - 3.))
        d = e.tick(Observation(95., corner, tracks=[robot_at(r, 95.)]))
        self.assertEqual(d.state, 'DODGE')
        self.assertLessEqual(max(abs(d.goal[0]), abs(d.goal[1])), BOUND - 1. + 1e-9)

    def test_runs_for_the_diagonal_zone_at_2_00(self):
        e, pose = hidden()
        d = e.tick(Observation(120., pose))
        self.assertEqual(e.state, 'FLEE')
        self.assertIn('2:00', e.flee_reason)
        sx, sy = zone(pose)
        far = (-sx * 1.0, -sy * 1.0, 0.)
        self.assertEqual(e.tick(Observation(140., far)).result, 'extracted')

    def test_typical_profile_unchanged(self):
        self.assertEqual(EVADER_PROFILES['typical']['leave_mode'], 'early')
        self.assertNotIn('scan_s', EVADER_PROFILES['typical'])


if __name__ == '__main__':
    unittest.main()
