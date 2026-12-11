"""Evader profile 'johnny' (leave_mode 'timeline', Johnny 2026-12-11 12:55): random open hide at once, stationary for the
minute (unless discovered after 1:00), after it run the moment the Hunter is sensed, at 2:00 run anyway; never past the border."""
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

    def test_before_1_00_nothing_is_the_hunter(self):
        e, pose = hidden()
        for t in (25., 40., 59.):            # a person walking right beside us
            d = e.tick(Observation(t, pose, tracks=[robot_at((pose[0] + 1., pose[1]), t, vx=-.5)]))
            self.assertEqual((d.state, d.velocity), ('HIDE', (0., 0.)))

    def test_stationary_minute_ignores_a_hunter_far_away(self):
        e, pose = hidden()                   # arrived at 20 s: still until 80 s
        far = (pose[0] * .2, pose[1] * .2)
        for t in (62., 66., 70., 75.):
            d = e.tick(Observation(t, pose, tracks=[robot_at(far, t)]))
            self.assertEqual((d.state, d.velocity), ('HIDE', (0., 0.)))

    def test_stationary_minute_leaves_if_discovered_after_1_00(self):
        e, pose = hidden()
        e.tick(Observation(70., pose, tracks=[robot_at((pose[0] + 1., pose[1]), 70.)]))   # within 2 m
        self.assertEqual(e.state, 'FLEE')
        self.assertIn('discovered', e.flee_reason)

    def test_after_the_minute_holds_still_when_no_hunter(self):
        e, pose = hidden()
        d = e.tick(Observation(90., pose))
        self.assertEqual((d.state, d.velocity), ('HIDE', (0., 0.)))

    def test_after_the_minute_a_hunter_anywhere_means_run_now(self):
        e, pose = hidden()
        far = (-pose[0] * .5, -pose[1] * .5)  # across the field, standing still
        d = e.tick(Observation(90., pose, tracks=[robot_at(far, 90.)]))
        self.assertEqual(d.state, 'HIDE')      # first sighting: held 0 s
        e.tick(Observation(90.3, pose, tracks=[robot_at(far, 90.3)]))
        e.tick(Observation(90.6, pose, tracks=[robot_at(far, 90.6)]))
        self.assertEqual(e.state, 'FLEE')
        self.assertIn('Hunter sensed', e.flee_reason)

    def test_one_scan_blip_does_not_count(self):
        e, pose = hidden()
        far = (-pose[0] * .5, -pose[1] * .5)
        e.tick(Observation(90., pose, tracks=[robot_at(far, 90.)]))
        e.tick(Observation(90.3, pose))       # gone
        e.tick(Observation(90.6, pose, tracks=[robot_at(far, 90.6)]))
        self.assertEqual(e.state, 'HIDE')

    def test_runs_for_the_diagonal_zone_at_2_00(self):
        e, pose = hidden()
        d = e.tick(Observation(120., pose))
        self.assertEqual(e.state, 'FLEE')
        self.assertIn('2:00', e.flee_reason)
        sx, sy = zone(pose)
        # 13:35 Evader round: stopped 7-13 cm past the corner = short for the referee. Now 2 m in on both axes.
        self.assertNotEqual(e.tick(Observation(140., (-sx * .15, -sy * .15, 0.))).result, 'extracted')
        self.assertNotEqual(e.tick(Observation(141., (-sx * 1.5, -sy * 1.5, 0.))).result, 'extracted')
        self.assertEqual(e.tick(Observation(142., (-sx * 2.1, -sy * 2.1, 0.))).result, 'extracted')

    def test_escape_plan_ends_2_m_inside_the_diagonal_zone(self):
        e, pose = hidden()
        e.tick(Observation(120., pose))
        sx, sy = zone(pose)
        cost, route = e.plan_escape(pose[:3], None)
        self.assertTrue(route)
        gx, gy = route[-1][:2]
        self.assertLess(gx * sx, -2.)
        self.assertLess(gy * sy, -2.)
        self.assertLess(max(abs(gx), abs(gy)), BOUND - .5)

    def test_typical_profile_unchanged(self):
        self.assertEqual(EVADER_PROFILES['typical']['leave_mode'], 'early')
        self.assertNotIn('scan_s', EVADER_PROFILES['typical'])


if __name__ == '__main__':
    unittest.main()
