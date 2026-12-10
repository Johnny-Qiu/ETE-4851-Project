"""T2 review of the crab dodge (247aa6e, 2026-12-10): faults 1-4 fixed in pass_planner.CrabDodge / PassPlanner."""
import math
import unittest

from robot_navigation.pass_planner import FRIDAY_V5, CRAB_LOCK_DEG_FALLBACK, CrabDodge, crab_lock_rad


def oncoming(t, rx0=5., y=.3, moving_for=2.):
    return [dict(id='r1', seen=t, known_post=False, grey_block=False, x=rx0 - .8 * t, y=y, vx=-.8, vy=0.,
                 yaw=math.pi, length=.45, width=.3, moving_for=moving_for)]


def warm(d, t, tracks_at):
    for i in range(10, -1, -1):
        d.update_tracks(t - i * .1, tracks_at(t - i * .1))


def drive(d, heading_deg=0., match_t0=60., crab=True, until=14., goal=(10., 0., 0.), tracks=oncoming):
    """The review's mismatch.py scene: oncoming robot at 0.8 m/s, 0.3 m to the side, goal 10 m ahead."""
    x = y = 0.
    th = math.radians(heading_deg)
    t, used, end = 0., 0, None
    while t < until:
        d.update_tracks(t, tracks(t))
        o = d.command(t, None if match_t0 is None else match_t0 + t, (x, y, th), 1., goal, 1., 0., False)
        if o is None:
            if used:
                end = t
                break
            v, vy = 1., 0.
        else:
            v, _k, vy = o
            used += 1
        if not crab:
            vy = 0.
        x += (v * math.cos(th) - vy * math.sin(th)) * .05
        y += (v * math.sin(th) + vy * math.cos(th)) * .05
        t += .05
    return used, end


class Fault1Clock(unittest.TestCase):
    def test_no_referee_clock_no_dodge(self):
        d = CrabDodge([], [])
        self.assertEqual(drive(d, match_t0=None), (0, None))

    def test_min_start_is_referee_time_not_per_leg(self):
        self.assertEqual(drive(CrabDodge([], []), match_t0=5., until=4.)[0], 0)   # 5-9 s of the match: before 20 s
        self.assertGreater(drive(CrabDodge([], []), match_t0=110.)[0], 0)          # 110 s into the heat: dodges


class Fault2Clutter(unittest.TestCase):
    def test_unconfirmed_slow_or_known_tracks_are_not_rivals(self):
        for bad in (dict(moving_for=0.3), dict(vx=-.1), dict(known_post=True), dict(grey_block=True)):
            d = CrabDodge([], [], clutter_filter=False)
            d.update_tracks(0., [dict(oncoming(0.)[0], **bad)])
            self.assertEqual(d.rivals(0., (0., 0., 0.)), [], bad)
        d = CrabDodge([], [], clutter_filter=False)
        d.update_tracks(0., oncoming(0.))
        self.assertEqual(d.rivals(0., (0., 0., 0.)), [])              # confirmed but no history yet: not predictable
        d = CrabDodge([], [], clutter_filter=False)
        warm(d, 0., oncoming)
        self.assertEqual(len(d.rivals(0., (0., 0., 0.))), 1)


class Fault3Ends(unittest.TestCase):
    def test_heading_off_the_goal_line_does_not_start(self):
        self.assertEqual(drive(CrabDodge([], []), heading_deg=10.)[0], 0)

    def test_every_pass_ends_by_max_pass_s(self):
        for hd in (0., 5., -5.):
            used, end = drive(CrabDodge([], []), heading_deg=hd, until=30.)
            self.assertGreater(used, 0, hd)
            self.assertIsNotNone(end, hd)
            self.assertLessEqual(used * .05, FRIDAY_V5['max_pass_s'] + .1, hd)

    def test_max_pass_s_latches(self):
        d = CrabDodge([], [], overrides=dict(FRIDAY_V5, abreast_tol_m=-1.))   # never ABREAST: only the timer ends it
        used, end = drive(d, until=30.)
        self.assertIsNotNone(end)
        self.assertEqual(d.pp.timeouts, 1)

    def test_ends_at_the_goal(self):
        d = CrabDodge([], [], overrides=dict(FRIDAY_V5, max_pass_s=0., abreast_tol_m=-1.))
        used, end = drive(d, goal=(4., 0., 0.), until=30.)
        self.assertIsNotNone(end)
        self.assertLess(end, 4.)                          # 1 m/s: the goal (minus 0.5 m) is reached ~3.5 s in


class Fault4CrabAndLock(unittest.TestCase):
    def test_lock_from_drive_status(self):
        self.assertAlmostEqual(crab_lock_rad(None), math.radians(CRAB_LOCK_DEG_FALLBACK))
        self.assertAlmostEqual(crab_lock_rad({'crab_lock_deg': [14.2, 13.9, 16.]}), math.radians(13.9))
        self.assertAlmostEqual(crab_lock_rad({'crab_lock_deg': ['x', 90, -1]}), math.radians(CRAB_LOCK_DEG_FALLBACK))

    def test_command_uses_the_given_lock(self):
        d = CrabDodge([], [])
        warm(d, 0., oncoming)
        out = d.command(0., 100., (0., 0., 0.), 1., (10., 0., 0.), 1., 0., False, math.radians(10.))
        self.assertIsNotNone(out)
        self.assertLessEqual(abs(out[2]), out[0] * math.tan(math.radians(10.)) + 1e-9)


class DesignRulePredictable(unittest.TestCase):
    """Johnny 06:30: dodge only a predictable differential-drive rival (CTRV fit); erratic / jumping tracks get none."""

    def test_ctrv_fit_and_prediction_follow_a_curve(self):
        from robot_navigation.pass_planner import ctrv_fit, predict
        w, sp = .4, .8
        pts = [(t * .1, sp / w * math.sin(w * t * .1), sp / w * (1 - math.cos(w * t * .1))) for t in range(12)]
        fit = ctrv_fit(pts)
        self.assertAlmostEqual(fit[0], sp, delta=.02)
        self.assertAlmostEqual(fit[2], w, delta=.02)
        self.assertLess(fit[3], .01)
        rv = dict(x=pts[-1][1], y=pts[-1][2], yaw=0., vx=sp * math.cos(fit[1]), vy=sp * math.sin(fit[1]), wz=fit[2])
        x, y, _ = predict(rv, 2.)
        T = 1.1 + 2.
        self.assertLess(math.hypot(x - sp / w * math.sin(w * T), y - sp / w * (1 - math.cos(w * T))), .05)

    def test_jumping_track_is_not_a_rival(self):
        import random
        rng = random.Random(1)
        d = CrabDodge([], [], clutter_filter=False)
        for i in range(12):        # clutter: blobs swap along the arc, the 'track' jumps 0.2-0.4 m between scans
            t = i * .1
            d.update_tracks(t, [dict(oncoming(t)[0], x=3. + rng.uniform(-.4, .4), y=rng.uniform(-.4, .4))])
        self.assertEqual(d.rivals(1.1, (0., 0., 0.)), [])
        self.assertGreater(d.unpredictable, 0)


class ReReviewStoppedRival(unittest.TestCase):
    """T2 re-review: a rival that stops (or vanishes) during the pass stays a rival until the pass ends."""

    def test_stopped_and_vanished_rivals_kept_during_a_pass(self):
        d = CrabDodge([], [], clutter_filter=False)
        warm(d, 0., oncoming)
        self.assertIsNotNone(d.command(0., 100., (0., 0., 0.), 1., (10., 0., 0.), 1., 0., False))
        self.assertNotEqual(d.pp.state, 'IDLE')
        stopped = [dict(oncoming(.1)[0], vx=0., moving_for=0.)]
        d.update_tracks(.1, stopped)
        rv = d.rivals(.1, (0., 0., 0.), active=True)
        self.assertEqual(len(rv), 1)
        self.assertEqual((rv[0]['vx'], rv[0]['vy']), (0., 0.))
        self.assertEqual(d.rivals(.1, (0., 0., 0.)), [])                 # it could not START a pass
        d.update_tracks(.2, [])                                            # gone from the tracks
        rv = d.rivals(.2, (0., 0., 0.), active=True)
        self.assertEqual(len(rv), 1)
        self.assertAlmostEqual(rv[0]['x'], stopped[0]['x'])


if __name__ == '__main__':
    unittest.main()
