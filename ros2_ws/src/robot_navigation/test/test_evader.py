import math
import unittest

from robot_navigation.evader import Evader, _box_corners, _seg_hits_box
from robot_navigation.events import Observation, Track

BLOCK = (3., -4., .3, .41, .20)


def zone_key(p):
    return (p[0] > 0, p[1] > 0)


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

    def test_random_hide_pick_spreads_over_equally_good_covers(self):
        # Four symmetric pinwheel-style blocks: 'best' always takes the same one, 'random' uses them all.
        blocks = [(6. * math.cos(a) - .61 * math.sin(a), 6. * math.sin(a) + .61 * math.cos(a), a + math.pi / 2, .41, .20)
                  for a in (0., math.pi / 2, math.pi, 1.5 * math.pi)]   # 2 ft off each centerline
        best = {tuple(round(v, 2) for v in Evader(blocks, hide_seed=s).hide) for s in range(20)}
        self.assertEqual(len(best), 1)
        picked = {zone_key(Evader(blocks, hide_pick='random', hide_seed=s).hide) for s in range(40)}
        self.assertEqual(len(picked), 4)
        # The re-choice after the scan stays at the block drawn first.
        for s in range(10):
            e = Evader(blocks, hide_pick='random', hide_seed=s)
            first = e.hide
            for _ in range(5):
                e.hide, e.hide_yaw = e._choose_hide(e.hide_mode, e.hide_gap, e.hide_offset)
                self.assertLess(math.dist(e.hide, first), .5)
        # A cover far below the best is never picked.
        weak = blocks[:1] + [(2., 2.)]
        for s in range(20):
            e = Evader(weak, hide_pick='random', hide_pick_margin=0., hide_seed=s)
            self.assertEqual(e.hide, Evader(weak).hide)

    def test_hide_is_reachable_and_clear_of_the_block(self):
        e = Evader([BLOCK])
        self.assertTrue(e.approach_clear(*e.hide, e.hide_yaw))
        self.assertTrue(e._clear_of_covers(*e.hide, e.hide_yaw, e.hide_gap - 1e-6))

    def test_scan_finds_blocks_then_deploys_behind_one(self):
        e = Evader(scan_turn_rad=0.)  # nothing known up front; no scan turn
        blk = Track('block7', 3., -4., seen=0., yaw=math.atan2(-4., 3.) + math.pi / 2, length=.41, width=.20,
                    grey_block=True)
        self.assertEqual(e.tick(Observation(0., (0., 0., 0.), tracks=[blk])).state, 'SCAN')
        d = e.tick(Observation(1.05, (0., 0., 0.), tracks=[blk]))
        self.assertEqual(d.state, 'DEPLOY')
        self.assertLess(math.dist(e.hide, blk.xy), 1.)
        self.assertGreaterEqual(e.hidden_fraction(*e.hide, e.hide_yaw, views=((0., 0.),)), .99)  # from the spawn

    def test_scan_turn_reverses_through_half_a_turn_then_deploys(self):
        e = Evader()
        e.tick(Observation(0., (0., 0., 0.)))
        t, yaw, n = 1.05, 0., 0
        while True:
            d = e.tick(Observation(t, (0., 0., yaw)))
            if d.state != 'SCAN':
                break
            self.assertLess(d.velocity[0], 0)            # reversing on full lock
            yaw = math.remainder(yaw + d.velocity[1] * .05, 2 * math.pi)
            t, n = t + .05, n + 1
        self.assertEqual(d.state, 'DEPLOY')
        self.assertGreater(n * .05 * .4 / e.turn_radius, math.pi - .1)   # turned about 180 deg first

    def deploy_decision(self, **kw):
        e = Evader(scan_turn_rad=0., **kw)
        blk = Track('block7', 3., -4., seen=0., yaw=math.atan2(-4., 3.) + math.pi / 2, length=.41, width=.20,
                    grey_block=True)
        e.tick(Observation(0., (0., 0., 0.), tracks=[blk]))
        return e, e.tick(Observation(1.05, (0., 0., 0.), tracks=[blk]))

    def test_deploy_speed_sets_the_drive_to_the_hide_and_defaults_to_today(self):
        _, d = self.deploy_decision()
        self.assertEqual((d.state, d.speed_limit), ('DEPLOY', None))      # event_node default 1.0
        _, d = self.deploy_decision(deploy_speed=1.5)
        self.assertEqual((d.state, d.speed_limit), ('DEPLOY', 1.5))

    def test_deploy_speed_keeps_the_scan_turn_and_the_forward_only_limit(self):
        e = Evader(deploy_speed=1.5)
        e.tick(Observation(0., (0., 0., 0.)))
        self.assertEqual(e.tick(Observation(1.05, (0., 0., 0.))).state, 'SCAN')   # scan turn still runs
        self.assertEqual(Evader(deploy_speed=1.5, straight_approach=True).deploy_speed_limit, .4)

    def test_block_track_becomes_a_full_block_behind_the_visible_face(self):
        e = Evader()
        me = (0., 0., 0.)
        # Long face seen: 0.38 x 0.05 m face 3 m ahead, normal along +x.
        b = e.block_from_track(Track('b', 3., 0., yaw=math.pi / 2, length=.38, width=.05, grey_block=True), me)
        self.assertAlmostEqual(b[0], 3. + (.2032 - .05) / 2, places=3)
        self.assertEqual(b[3:], (.4064, .2032))
        self.assertAlmostEqual(abs(math.sin(b[2])), 1., places=6)
        # 8 in end seen: long axis turned 90 deg, centre pushed half the 16 in length.
        b = e.block_from_track(Track('b', 3., 0., yaw=math.pi / 2, length=.15, width=.05, grey_block=True), me)
        self.assertAlmostEqual(b[0], 3. + (.4064 - .05) / 2, places=3)
        self.assertAlmostEqual(abs(math.cos(b[2])), 1., places=6)
        # Can't tell: 16 x 16 in square. Without our pose (or block_fit off): the track as-is.
        self.assertEqual(e.block_from_track(Track('b', 3., 0., length=.25, width=.05), me)[3:], (.4064, .4064))
        self.assertEqual(e.block_from_track(Track('b', 3., 0., length=.25, width=.05)), (3., 0., 0., .25, .05))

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
        self.assertTrue(e.tick(Observation(62, p, tracks=[near])).state.startswith('FLEE'))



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


class EvaderV5Stall(unittest.TestCase):
    """v5 stall mode (off by default: it did not beat v4 on the scorecard, see EVADER_TUNING_LOG.md)."""
    FACE = EvaderV4.FACE

    def test_off_by_default(self):
        e = Evader([self.FACE])
        self.assertFalse(e.stall)

    def test_lead_positive_when_chased_negative_when_hunter_ahead(self):
        e = Evader()                           # safe zone x < 0, y < 0
        pose, route = (3.5, 3.5, -3 * math.pi / 4), [(-1., -1.)]
        self.assertGreater(e.route_lead(pose, route, (5., 5.)), 1.5)     # 2.1 m behind us
        self.assertLess(e.route_lead(pose, route, (1., 1.)), 0.)         # on our route
        bend = [(-1., 3.5), (-1., -1.)]                                  # an L route: it cuts the corner
        self.assertLess(e.route_lead((3.5, 3.5, math.pi), bend, (5.5, 3.5)), 0.)

    def _flee_with_hunter(self, hunter_xy, t=70.):
        """Hide, then the Hunter at hunter_xy drives straight at us (discovered) -> FLEE; returns the next tick."""
        e = Evader([self.FACE], stall=True)
        p = (*e.hide, e.hide_yaw)
        e.tick(Observation(10., p))
        d = math.dist(p[:2], hunter_xy)
        ux, uy = (p[0] - hunter_xy[0]) / d, (p[1] - hunter_xy[1]) / d
        trk = lambda now: Track('hunter', *hunter_xy, vx=ux, vy=uy, seen=now, moving_for=1)
        e.tick(Observation(t, p, tracks=[trk(t)]))
        e.tick(Observation(t + .15, p, tracks=[trk(t + .15)]))
        self.assertEqual(e.state, 'FLEE')
        self.assertTrue(e.flee_reason.startswith(('discovered', 'Hunter within')), e.flee_reason)
        e.backout_from = None                      # skip the backout to look at the route decision
        return e, p, e.tick(Observation(t + .2, p, tracks=[trk(t + .2)]))

    def test_stalls_behind_cover_when_the_hunter_blocks_the_escape(self):
        e, p, d = self._flee_with_hunter((-1.8, -2.4))   # between our hide and the origin
        self.assertEqual(d.state, 'FLEE_STALL')
        self.assertTrue(e.stalling)
        q = e.stall_goal
        self.assertGreater(math.dist(q, (-1.8, -2.4)), math.dist(p[:2], (-1.8, -2.4)))   # not toward it
        self.assertGreater(e.hidden_fraction(q[0], q[1], 0., views=[(-1.8, -2.4)]), .3)   # cover in between

    def test_no_stall_when_the_hunter_is_behind_us(self):
        e, p, d = self._flee_with_hunter((-5.5, -6.5))
        self.assertFalse(e.stalling)
        self.assertTrue(d.state.startswith('FLEE'))
        self.assertNotEqual(d.state, 'FLEE_STALL')

    def test_breaks_for_the_zone_once_the_lead_opens(self):
        e, p, d = self._flee_with_hunter((-1.8, -2.4))
        self.assertTrue(e.stalling)
        far = Track('hunter', -6., -7., seen=71.)            # Hunter went round the far side
        d = e.tick(Observation(71., p, tracks=[far]))
        self.assertFalse(e.stalling)
        self.assertEqual(d.state, 'FLEE')
        self.assertIn('lead', e.stall_reason)

    def test_does_not_stop_at_the_hold_point_with_the_hunter_close(self):
        e, p, d = self._flee_with_hunter((-1.8, -2.4))
        q = e.stall_goal
        here = (q[0], q[1], 0.)
        # 1.5 m off the hold point, clear of the block (q + (1.5, 1.5) lands inside the block footprint, now dropped
        # as a block face, EvaderBlockTracks)
        near = Track('hunter', q[0] + 1.5, q[1] - 1.5, seen=70.3)
        self.assertFalse(e.on_block(near))
        d = e.tick(Observation(70.3, here, tracks=[near]))
        if d.state == 'FLEE_STALL':
            self.assertIsNone(d.velocity)       # a new goal, not a stop
            self.assertIsNotNone(d.goal)


class EvaderV6(unittest.TestCase):
    def _hidden(self, **kw):
        e = Evader(**kw)
        p = (*e.hide, e.hide_yaw)
        e.tick(Observation(10., p))
        return e, p

    def test_patient_stays_until_discovered(self):
        e, p = self._hidden(leave_mode='patient')
        far = Track('hunter', -4., -4., vx=-1., seen=75., moving_for=1)   # far, not coming: early would leave
        self.assertEqual(e.tick(Observation(75., p, tracks=[far])).state, 'HIDE')
        self.assertEqual(e.tick(Observation(80., p)).state, 'HIDE')        # not in view: still waits
        early, p2 = self._hidden()
        self.assertTrue(early.tick(Observation(80., p2)).state.startswith('FLEE'))

    def test_leaves_when_a_forward_looking_hunter_drives_away(self):
        for fov, expect in ((180., 'FLEE'), (360., 'HIDE')):
            e, p = self._hidden(hunter_fov_deg=fov, go_margin_s=99., threat_radius=0.)
            ux, uy = math.cos(math.atan2(p[1], p[0])), math.sin(math.atan2(p[1], p[0]))
            # 5 m toward the centre from us, driving further away from us
            h = lambda t: Track('hunter', p[0] - 5 * ux, p[1] - 5 * uy, vx=-ux, vy=-uy, seen=t, moving_for=1)
            e.tick(Observation(75., p, tracks=[h(75.)]))
            d = e.tick(Observation(75.1, p, tracks=[h(75.1)]))
            self.assertTrue(d.state.startswith(expect), (fov, d.state, e.flee_reason))

    def test_route_behind_a_forward_looking_hunter_is_not_exposed(self):
        e = Evader(hunter_fov_deg=180.)
        e.hunter_heading = (0., 0.)            # facing +x
        self.assertTrue(e._exposed((3., 0.), (0., 0.)))
        self.assertFalse(e._exposed((-3., 0.), (0., 0.)))


class EvaderDeployFallback(unittest.TestCase):
    """v7: seed 5080 parked 4 cm off but 9 deg off the hide yaw, retried for 54 s and gave up (rule loss)."""

    def test_accepts_a_near_miss_that_hides_as_well(self):
        e = Evader([BLOCK], scan_s=0.)
        pose = (e.hide[0] + .04, e.hide[1], e.hide_yaw + .16)
        self.assertGreaterEqual(e.hidden_fraction(*pose), e.hidden - e.park_accept_hidden)
        self.assertEqual(e.tick(Observation(10., pose)).state, 'HIDE')

    def test_parks_anywhere_in_one_zone_after_settle_time(self):
        far = (2., 2., 0.)
        self.assertNotEqual(Evader([BLOCK], scan_s=0.).tick(Observation(30., far)).state, 'HIDE')
        self.assertEqual(Evader([BLOCK], scan_s=0.).tick(Observation(46., far)).state, 'HIDE')
        on_line = (0.05, 2., 0.)                     # straddles a centerline: not a legal park
        d = Evader([BLOCK], scan_s=0.).tick(Observation(51., on_line))
        self.assertNotIn(d.state, ('HIDE', 'DEPLOY_STOP'))

    def test_arrival_waits_until_the_car_has_settled(self):
        # CoppeliaSim C2 2026-12-08 seed 1: HIDE on the first slow tick while the car still rocked from the stop
        # pulse = movement in the stationary minute. With arrive_still_s the minute starts after the settle.
        e = Evader([BLOCK], scan_s=0.)
        e.arrive_still_s = .4
        pose = (*e.hide, e.hide_yaw)
        self.assertNotEqual(e.tick(Observation(10., pose, linear_speed_mps=.2)).state, 'HIDE')
        self.assertNotEqual(e.tick(Observation(10.1, pose)).state, 'HIDE')
        self.assertNotEqual(e.tick(Observation(10.3, pose)).state, 'HIDE')
        self.assertEqual(e.tick(Observation(10.55, pose)).state, 'HIDE')
        self.assertAlmostEqual(e.arrive, 10.55)

    def test_at_the_hide_it_stops_to_settle_instead_of_resending_the_goal(self):
        # CoppeliaSim planner_1208d (12/12 HIDE only at the 50 s DEPLOY_STOP): the re-sent reached goal made the simple
        # follower back up and re-approach every ~4 s, never still for arrive_still_s.
        e = Evader([BLOCK], scan_s=0.)
        e.arrive_still_s = .4
        pose = (*e.hide, e.hide_yaw)
        d = e.tick(Observation(26., pose, linear_speed_mps=.5))
        self.assertEqual(d.state, 'DEPLOY_SETTLE')
        self.assertEqual(d.velocity, (0., 0.))
        self.assertIsNone(d.goal)
        self.assertEqual(e.tick(Observation(26.5, pose)).state, 'DEPLOY_SETTLE')
        self.assertEqual(e.tick(Observation(26.95, pose)).state, 'HIDE')

    def test_away_from_the_hide_it_still_drives_to_it(self):
        e = Evader([BLOCK], scan_s=0.)
        e.arrive_still_s = .4
        hx, hy = e.hide
        d = e.tick(Observation(26., (hx + 1., hy, e.hide_yaw), linear_speed_mps=.5))
        self.assertIsNotNone(d.goal)
        self.assertIsNone(d.velocity)


class EvaderPocket(unittest.TestCase):
    POCKET = (7.7635, 7.7635, math.pi / 4)       # back face midpoint, outward yaw (config/event_posts.json)

    def _e(self):
        return Evader([BLOCK], scan_s=0., pocket_hide=True, pockets=[self.POCKET])

    def test_hide_is_in_the_pocket_nose_out(self):
        e = self._e()
        along, lat, h = e.pocket_frame((*e.hide, e.hide_yaw))
        self.assertAlmostEqual(along, e.pocket_gap + e.car[0] / 2)
        self.assertAlmostEqual(lat, 0.)
        self.assertAlmostEqual(h, 0.)

    def test_reverses_in_and_steers_toward_the_axis(self):
        e = self._e()
        c, s = math.cos(math.pi / 4), math.sin(math.pi / 4)
        stage = e.pocket_gap + e.car[0] / 2 + e.pocket_stage_m
        at = lambda a, l: (self.POCKET[0] + a * c - l * s, self.POCKET[1] + a * s + l * c, math.pi / 4)
        far = e.tick(Observation(10., (3., 3.5, 0.)))                          # first goal: beside the U
        along, lat, _ = e.pocket_frame((*far.goal[:2], 0.))
        self.assertEqual(far.state, 'DEPLOY')
        self.assertAlmostEqual(abs(lat), e.pocket_side_m)
        self.assertGreater(along, e.car[0] / 2)
        e.pocket_side_done = True
        self.assertEqual(e.tick(Observation(11., (3., 3., 0.))).goal[:2], at(stage, 0.)[:2])   # then staging
        d = e.tick(Observation(20., at(stage, .05)))
        self.assertEqual(d.state, 'DEPLOY_POCKET')
        self.assertLess(d.velocity[0], 0.)
        self.assertGreater(d.velocity[1], 0.)    # left of the axis, reversing: yaw left so the tail swings right
        self.assertEqual(e.tick(Observation(25., e.hide + (e.hide_yaw,))).state, 'HIDE')

    def test_flee_starts_straight_out_of_the_pocket(self):
        e = self._e()
        p = (*e.hide, e.hide_yaw)
        e.pocket_staged = True
        self.assertEqual(e.tick(Observation(20., p)).state, 'HIDE')
        h = Track('hunter', p[0] - 1.5, p[1] - 1.5, seen=81., moving_for=1)
        d = e.tick(Observation(81., p, tracks=[h]))
        self.assertEqual(d.state, 'FLEE_POCKET_EXIT')
        self.assertGreater(d.velocity[0], 0.)


class V8Test(unittest.TestCase):
    """v8: stealth routing, wide planner box, big-cover filter for the juke / re-hide."""

    def test_stealth_cost_counts_only_exposure_until_chased(self):
        e = Evader(covers=[(5., 5., 0., .4, .2)], stealth=True, hunter_range=6.)
        e._now = 70.
        far, near = (12., 0.), (3., 0.)
        self.assertEqual(e._step_cost(far, 30., .5, (0., 0.)), 0.)            # outside its 6 m range: free
        self.assertAlmostEqual(e._step_cost(near, 30., .5, (0., 0.)), 3.)    # in view: 6 s per s
        e.chased_at = 69.5                                                   # now it is coming at us: race cost
        self.assertGreater(e._step_cost(far, 30., .5, (0., 0.)), 0.)

    def test_chased_is_set_by_a_hunter_heading_at_us(self):
        e = Evader(covers=[(5., 5., 0., .4, .2)], stealth=True)
        p = (8., 8., 0.)
        h = Track('hunter', 4., 4., vx=.7, vy=.7, seen=80., moving_for=1)
        e.tick(Observation(80., p, tracks=[h]))
        self.assertTrue(e.chased)
        e._now = 83.
        self.assertFalse(e.chased)

    def test_wide_routes_can_leave_the_near_box(self):
        e = Evader(covers=[(5., 5., 0., .4, .2)], wide_routes=True, stealth=True, hunter_range=10.)
        e.home = (1, 1)
        e._now = 70.
        cost, route = e.plan_escape((7., 7., 0.), (0., 0.))
        self.assertTrue(route)
        self.assertGreater(max(math.hypot(*q) for q in route), 9.)   # goes round outside the Hunter's 10 m

    def test_big_cover_filter_merges_close_blocks(self):
        blocks = [(3., 3., 0., .41, .2), (3., 3.5, 0., .41, .2), (-4., 2., 0., .41, .2), (7.7, 7.7, 0., .81, .41)]
        e = Evader(covers=blocks, stall_min_cover_m=.7)
        big = e._stall_covers()
        self.assertEqual(len(big), 2)                                # the post + one merged pair; lone block dropped
        self.assertTrue(any(abs(b[0] - 3.) < .01 and b[4] > .6 for b in big))


if __name__ == '__main__':
    unittest.main()


class EvaderTallOpponent(unittest.TestCase):
    """v10 (2026-12-07): opponents whose sensor sees over 8 in cover; open hides; stationary-minute discovery cap."""

    def test_no_cover_hides_from_a_tall_opponent(self):
        e = Evader([BLOCK], cover_hides=False)
        self.assertEqual(e.hidden_fraction(3.5, -4.7, 0.), 0.)
        self.assertTrue(e._exposed((3.5, -4.7), (0., 0.)))
        self.assertFalse(Evader([BLOCK])._exposed((3.3, -4.4), (2.7, -3.6)))

    def test_open_hide_is_far_out_in_one_zone_facing_the_origin(self):
        for seed in range(10):
            e = Evader([BLOCK], cover_hides=False, open_hide_r=(11., 12., 13.), max_escape=15., hide_pick='random',
                       hide_seed=seed)
            r = math.hypot(*e.hide)
            self.assertGreaterEqual(r, 11. - 1e-6)
            self.assertLess(abs(math.remainder(e.hide_yaw - math.atan2(-e.hide[1], -e.hide[0]), 2 * math.pi)), 1e-6)
            fp = _box_corners((*e.hide, e.hide_yaw, *e.car))
            self.assertEqual(len({zone_key(p) for p in fp}), 1)

    def test_typical_profile_hides_outside_the_hunter_range(self):
        from robot_navigation.evader import EVADER_PROFILES
        kw = EVADER_PROFILES['typical']
        for seed in range(10):
            e = Evader([BLOCK], hide_seed=seed, **kw)
            self.assertGreater(math.hypot(*e.hide), kw['hunter_range'])

    def test_discovery_cap_ignores_a_far_hunter_in_the_stationary_minute(self):
        def flee_reason(cap):
            e = Evader([BLOCK], hunter_range=6., discover_cap_m=cap)
            e.state, e.arrive = 'HIDE', 30.
            pose = (10., .6, math.pi)
            reason = None
            for i in range(10):   # Hunter 7 -> 6.1 m away (cap: 6 - 0.5 m), driving straight at us at 1 m/s
                t = 61. + .1 * i
                h = Track('h', 3. + .1 * i, .6, 1., 0., seen=t)
                reason = e._flee_reason(Observation(now=t, pose=pose, tracks=[h]), h)
            return reason
        self.assertIsNotNone(flee_reason(None))
        self.assertIsNone(flee_reason(-.5))

    def test_still_hunter_whose_track_points_at_us_is_not_discovery_in_the_minute(self):
        """CoppeliaSim C2 simple_evader_typical_seed04_opp17 (2026-12-08): FLEE at 60.5 s while the scripted Hunter
        stood still 2-5.5 m away (it scans 60-63 s). Its track velocity pointed at us (our odometry creep) but the
        range did not close. In the minute, discovery needs >= 0.25 m/s and >= 0.25 m of closing."""
        from robot_navigation.evader import EVADER_PROFILES

        def run(track_v, closing_v, until=63.):
            e = Evader([], **dict(EVADER_PROFILES['typical'], hide_seed=1))
            pose = (*e.hide, e.hide_yaw)
            e.tick(Observation(50.2, pose))
            ux, uy = math.cos(pose[2]), math.sin(pose[2])   # Hunter 4 m ahead; unit vector us -> Hunter
            t = 60.
            while t < until:
                t = round(t + .05, 2)
                d = 4. - closing_v * (t - 60.)
                h = Track('h', pose[0] + ux * d, pose[1] + uy * d, -ux * track_v, -uy * track_v, seen=t)
                if e.tick(Observation(t, pose, tracks=[h])).state.startswith('FLEE'):
                    return t, e.flee_reason
            return None, None

        self.assertEqual(run(.08, 0.), (None, None))        # creep-sized velocity at us, range constant
        self.assertEqual(run(.5, 0.), (None, None))         # a big velocity at us, range constant
        t, why = run(.8, .8)                                # a real approach at 0.8 m/s
        self.assertTrue(why.startswith('discovered: Hunter heading at us'), why)
        self.assertLess(t, 60.8)


class EvaderFleeAway(unittest.TestCase):
    """T5 flee_away_deg (2026-12-09): CoppeliaSim s4/s7/s13/s16 lost when the first flee leg ran within 6-11 deg of
    the Hunter coming straight down our centreline."""

    @staticmethod
    def hidden_at_seed04(**kw):
        from robot_navigation.evader import EVADER_PROFILES
        from robot_navigation.event_common import zone
        e = Evader([], **dict(EVADER_PROFILES['typical'], hide_seed=1, **kw))
        e.hide, e.hide_yaw = (12.69, -.93), math.radians(-164.)
        pose = (*e.hide, e.hide_yaw)
        e.state, e.arrive, e.home = 'HIDE', 30., zone(pose)
        return e, pose

    def flee(self, **kw):
        """The Hunter drives at us at 1 m/s from 7 m along the match2d twin's seed04 line (it was at (6.57, 0.49)
        when we fled, our first leg 22 deg off it); returns (evader, pose, (flee time, track), next decision)."""
        e, pose = self.hidden_at_seed04(**kw)
        a = math.atan2(.49 - pose[1], 6.57 - pose[0])
        ux, uy = math.cos(a), math.sin(a)
        t = 70.
        while t < 76.:
            t = round(t + .05, 2)
            d = 7. - (t - 70.)
            h = Track('h', pose[0] + ux * d, pose[1] + uy * d, -ux, -uy, seen=t)
            dec = e.tick(Observation(t, pose, tracks=[h]))
            if e.state == 'FLEE':
                e.backout_from = None
                return e, pose, (t, h), e.tick(Observation(t + .05, pose, tracks=[h]))
        self.fail('never fled')

    @staticmethod
    def off_hunter_deg(pose, q, h):
        a = math.atan2(q[1] - pose[1], q[0] - pose[0]) - math.atan2(h.y - pose[1], h.x - pose[0])
        return abs(math.degrees(math.remainder(a, 2 * math.pi)))

    def test_off_by_default_the_first_leg_heads_at_the_hunter(self):
        e, pose, (_, h), d = self.flee()
        self.assertEqual(e.flee_away_deg, 0.)
        self.assertIsNone(e.flee_away)
        self.assertLess(self.off_hunter_deg(pose, e.route[0], h), 45.)

    def test_first_leg_goes_across_the_hunter_bearing_inside_the_field(self):
        from robot_navigation.event_common import inside
        e, pose, (_, h), d = self.flee(flee_away_deg=45.)
        self.assertEqual(d.state, 'FLEE')
        q = e.flee_away[0]
        self.assertEqual(e.route[0], q)
        self.assertGreaterEqual(self.off_hunter_deg(pose, q, h), 89.)
        self.assertAlmostEqual(math.dist(q, pose[:2]), 2.5, places=6)
        self.assertTrue(inside(q, .6))
        self.assertGreater(len(e.route), 1)                      # and the escape continues from it

    def test_side_waypoint_is_held_then_released(self):
        e, pose, (t, h), _ = self.flee(flee_away_deg=45.)
        q, until = e.flee_away
        self.assertAlmostEqual(until, t + 3., places=6)
        e.tick(Observation(t + 1., pose, tracks=[h]))              # replan time passed: still held
        self.assertEqual((e.flee_away[0], e.route[0]), (q, q))
        e.tick(Observation(t + 3.1, pose, tracks=[h]))             # hold time over: planned normally
        self.assertIsNone(e.flee_away)
        self.assertTrue(e.flee_away_tried)
        e2, _, (t2, h2), _ = self.flee(flee_away_deg=45.)
        q2 = e2.flee_away[0]
        near = (q2[0] + .3, q2[1], 0.)                             # within 0.5 m of the waypoint: released
        e2.tick(Observation(t2 + .5, near, tracks=[h2]))
        self.assertIsNone(e2.flee_away)

    def test_no_side_leg_when_the_first_leg_is_already_off_the_hunter(self):
        e, pose = self.hidden_at_seed04(flee_away_deg=45.)
        route = [(pose[0], pose[1] - 3.)]                         # due south; Hunter due west
        self.assertIsNone(e.flee_away_leg(pose, route, (pose[0] - 6., pose[1])))
        self.assertIsNotNone(e.flee_away_leg(pose, [(pose[0] - 3., pose[1])], (pose[0] - 6., pose[1])))

    def test_side_waypoint_outside_the_field_is_not_used(self):
        e, _ = self.hidden_at_seed04(flee_away_deg=45., flee_away_angles_deg=(90.,))
        pose = (14.2, 0., math.pi / 2)                             # 0.6 m line: both sides at x = 14.2 +- 0
        out = e.flee_away_leg(pose, [(14.2, 3.)], (14.2, 6.))      # Hunter due north, 1st leg north
        for q in (out or [])[:1]:
            self.assertLessEqual(abs(q[0]), 15.24 - .6)


class EvaderBlockTracks(unittest.TestCase):
    """CoppeliaSim C2 2026-12-08: the car's LiDAR tracker never sets grey_block, so block faces came through as still
    "Hunter" tracks (typical: HIDE held until discovered; strong: 'Hunter within 2 m' during deployment)."""
    CCW = [(6.096, .6096, math.pi / 2, .4064, .2032), (-.6096, 6.096, 0., .4064, .2032),
           (-6.096, -.6096, math.pi / 2, .4064, .2032), (.6096, -6.096, 0., .4064, .2032)]

    @staticmethod
    def face_track(block, now, toward):
        """Track at the middle of the block face that points toward `toward` (what the LiDAR sees), not grey."""
        x, y, yaw, L, W = block
        nx, ny = -math.sin(yaw), math.cos(yaw)
        if nx * (toward[0] - x) + ny * (toward[1] - y) < 0:
            nx, ny = -nx, -ny
        return Track('blk', x + nx * W / 2, y + ny * W / 2, seen=now, yaw=yaw, length=L, width=.05)

    def typical(self, **kw):
        from robot_navigation.evader import EVADER_PROFILES
        e = Evader([], **dict(EVADER_PROFILES['typical'], hide_seed=1, **kw))
        pose = (*e.hide, e.hide_yaw)
        e.tick(Observation(20., pose))
        self.assertEqual(e.state, 'HIDE')
        near = min(self.CCW, key=lambda b: math.dist(b[:2], pose[:2]))
        return e, pose, near

    def test_open_hide_leaves_after_the_minute_with_a_block_in_view(self):
        e, pose, near = self.typical(blocks=self.CCW)
        for i in range(5):
            t = 80.5 + .1 * i
            d = e.tick(Observation(t, pose, tracks=[self.face_track(near, t, pose)]))
        self.assertTrue(d.state.startswith('FLEE'), d.state)
        self.assertEqual(e.flee_reason, 'minute over, Hunter not in view')
        # Before the fix (no blocks known): the block face was a still Hunter between us and the zone; HIDE held.
        e, pose, near = self.typical()
        for i in range(5):
            t = 80.5 + .1 * i
            d = e.tick(Observation(t, pose, tracks=[self.face_track(near, t, pose)]))
        self.assertEqual(d.state, 'HIDE')

    def test_nose_in_at_a_cover_block_is_not_discovery(self):
        e = Evader([BLOCK])
        p = (*e.hide, e.hide_yaw)
        e.tick(Observation(20., p))
        self.assertEqual(e.state, 'HIDE')
        self.assertLess(math.dist(p[:2], BLOCK[:2]), e.close_radius)
        for i in range(10):
            t = 30. + .1 * i
            d = e.tick(Observation(t, p, tracks=[self.face_track(BLOCK, t, p)]))
            self.assertEqual(d.state, 'HIDE')

    def test_a_hunter_beside_a_block_is_still_the_hunter(self):
        e, pose, near = self.typical(blocks=self.CCW)
        x, y, yaw, L, W = near
        h = Track('h', x - .6 * math.sin(yaw) + .6 * math.cos(yaw), y + .6 * math.cos(yaw) + .6 * math.sin(yaw), seen=81.)
        self.assertFalse(e.on_block(h))
        self.assertTrue(e.on_block(self.face_track(near, 81., pose)))
        e.tick(Observation(81., pose, tracks=[h]))
        self.assertEqual(e.last_hunter, (81., h.x, h.y))

    def test_goals_are_preempted_only_while_fleeing(self):
        e = Evader()
        self.assertFalse(e.preempt_goals)
        e.state = 'HIDE'
        self.assertFalse(e.preempt_goals)
        e.state = 'FLEE'
        self.assertTrue(e.preempt_goals)
