"""Trader with other robots on the field (Event 4 heat 2 has three): wait beside a busy docking lane before
reordering, yield open-loop moves to robots, and never park in DEPART_WAIT_ROUTE when the next post is behind."""
import json
import math
from pathlib import Path
import unittest
from unittest import mock

from robot_navigation import trader
from robot_navigation.event_common import Observation, Track, distance
from robot_navigation.parameters import render
from robot_navigation.trader import TradingPost
from robot_navigation.trader_departure import departure_policy

ROOT = Path(__file__).resolve().parents[4]
CONFIG = ROOT / 'ros2_ws/src/robot_navigation/config'
POSTS = json.loads((CONFIG / 'event_posts.json').read_text())
BY_ID = {p['id']: p for p in POSTS}


def policy():
    geometry = json.loads((ROOT / 'johnny/config/robot_geometry.json').read_text())
    cad = json.loads((ROOT / 'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
    params = render((CONFIG / 'nav2_initial.yaml').read_text(), geometry, cad)
    fp = json.loads(params['local_costmap']['local_costmap']['ros__parameters']['footprint'])
    return departure_policy(geometry, (2 * max(abs(p[0]) for p in fp), 2 * max(abs(p[1]) for p in fp)), POSTS)


POLICY = policy()


def docked_robot(post, vx=0., vy=0.):
    ox, oy = post['opening']
    return Track('other', ox, oy, vx=vx, vy=vy, yaw=post['yaw'], length=.341, width=.28)


def two_posts():
    core = TradingPost((0, 0), [BY_ID['post_1'], BY_ID['post_2']], departure_policy=POLICY)
    core.order = ['post_1', 'post_2']
    return core


class OccupiedPost(unittest.TestCase):
    def setUp(self):
        # Written for the 8 s incoming horizon (robot default 3 s since 12-11): keep testing that logic.
        patcher = mock.patch.object(trader, 'INCOMING_S', 8.)
        patcher.start()
        self.addCleanup(patcher.stop)

    far = (3., 3., math.pi / 4)                 # in the inner square, well off post_1's docking lane

    def test_waits_before_reordering_then_reorders(self):
        core = two_posts()
        busy = dict(occupied_posts={'post_1'}, tracks=[docked_robot(BY_ID['post_1'])])
        d = core.tick(Observation(0., self.far, **busy))
        self.assertEqual(d.state, 'WAIT_POST')
        self.assertEqual(d.velocity, (0., 0.))                 # off the lane, nobody coming: wait right here
        self.assertEqual(core.order, ['post_1', 'post_2'])
        d = core.tick(Observation(trader.OCCUPIED_WAIT_S - .1, self.far, **busy))
        self.assertEqual(d.state, 'WAIT_POST')
        self.assertEqual(core.tick(Observation(trader.OCCUPIED_WAIT_S + .1, self.far, **busy)).state, 'REORDER')
        self.assertEqual(core.order, ['post_2', 'post_1'])

    def test_resumes_the_approach_when_the_post_frees(self):
        core = two_posts()
        core.tick(Observation(0., self.far, occupied_posts={'post_1'}, tracks=[docked_robot(BY_ID['post_1'])]))
        self.assertEqual(core.tick(Observation(5., self.far)).state, 'WAIT_POST')        # free for < RESUME_CLEAR_S
        self.assertEqual(core.tick(Observation(5. + trader.RESUME_CLEAR_S / 2, self.far)).state, 'WAIT_POST')
        d = core.tick(Observation(5. + trader.RESUME_CLEAR_S + .1, self.far))
        self.assertEqual(d.state, 'GO_TO_POST')
        self.assertEqual(core.order[0], 'post_1')
        self.assertIsNone(core.wait_since)

    def test_a_flicker_does_not_restart_the_wait(self):
        core = two_posts()
        busy = dict(occupied_posts={'post_1'}, tracks=[docked_robot(BY_ID['post_1'])])
        core.tick(Observation(0., self.far, **busy))
        core.tick(Observation(10., self.far))                                    # one frame without the track
        core.tick(Observation(10.2, self.far, **busy))
        self.assertEqual(core.wait_since, 0.)

    def test_near_staging_steps_off_the_run_in_without_reversing(self):
        post = BY_ID['post_1']
        nx, ny = post['outward']
        x, y, _ = post['staging']
        pose = [x + nx * 1.5, y + ny * 1.5, post['yaw']]                     # on the lane axis, 1.5 m out, facing in
        core = two_posts()
        core.wait_clear_m = None    # the step-aside path; wait_clear (Friday default) goes to the hold point instead
        # a second robot coming down the axis from far out, plus the docked one
        side = Track('incoming', x + nx * 6. - ny * 2., y + ny * 6. + nx * 2., vx=-(nx * .4 - ny * .1), vy=-(ny * .4 + nx * .1),
                     length=.341, width=.28)
        busy = dict(occupied_posts={'post_1'}, tracks=[docked_robot(post), side])
        moves = []
        for k in range(200):
            d = core.tick(Observation(k * .1, tuple(pose), **busy))
            self.assertEqual(d.state, 'WAIT_POST')
            self.assertIsNone(d.goal)
            v, w = d.velocity
            moves.append(v)
            if v:                                                            # car-like: no turning without moving
                self.assertLessEqual(abs(w / v), 1 / POLICY['turn_radius_m'] + 1e-9)
            else:
                self.assertEqual(w, 0.)
            pose[0] += v * math.cos(pose[2]) * .1; pose[1] += v * math.sin(pose[2]) * .1; pose[2] += w * .1
            if d.result == 'post occupied, waiting here' and k > 0:
                break
        self.assertGreaterEqual(min(moves), 0.)                              # pivot + forward only
        self.assertGreater(max(moves), 0.)
        self.assertGreaterEqual(core.run_in_gap(pose[:2], post), trader.WAIT_HERE_LANE_M - .05)
        # stepped to the side away from the incoming robot (it comes from the -n x ... +lateral side)
        lateral = lambda p: -(p[0] - x) * ny + (p[1] - y) * nx
        self.assertLess(lateral(pose) * lateral((side.x, side.y)), 0.)

    def test_far_out_on_the_run_in_goes_to_the_holding_point_facing_the_post(self):
        post = BY_ID['post_1']
        nx, ny = post['outward']
        x, y, _ = post['staging']
        pose = (x + nx * 3.8, y + ny * 3.8, post['yaw'])                     # on the axis, 3.8 m out
        coming = Track('other', pose[0] - ny * 2., pose[1] + nx * 2., vx=ny * .4, vy=-nx * .4, length=.341, width=.28)
        core = two_posts()
        d = core.tick(Observation(0., pose, occupied_posts={'post_1'}, tracks=[docked_robot(post), coming]))
        self.assertEqual(d.state, 'WAIT_POST')
        self.assertIsNotNone(d.goal)
        self.assertAlmostEqual(d.goal[2], post['yaw'])
        along = (d.goal[0] - x) * nx + (d.goal[1] - y) * ny
        self.assertAlmostEqual(along, trader.HOLD_OUT_M)
        self.assertEqual(d.goal_checker, 'staging_goal_checker')

    def test_robot_heading_into_the_lane_counts_as_busy(self):
        post = BY_ID['post_1']
        nx, ny = post['outward']
        x, y, _ = post['staging']
        # 3 m out on the axis, driving in at 0.5 m/s: reaches the lane within INCOMING_S
        incoming = Track('other', x + nx * 3., y + ny * 3., vx=-nx * .5, vy=-ny * .5, yaw=post['yaw'], length=.341, width=.28)
        core = two_posts()
        self.assertTrue(core.lane_busy(Observation(0., self.far, tracks=[incoming]), post, False))
        leaving = Track('other', x + nx * 3., y + ny * 3., vx=nx * .5, vy=ny * .5, length=.341, width=.28)
        self.assertFalse(core.lane_busy(Observation(0., self.far, tracks=[leaving]), post, False))
        block = Track('cover_0', x, y, grey_block=True)
        self.assertFalse(core.lane_busy(Observation(0., self.far, tracks=[block]), post, False))

    def test_no_wait_keeps_the_old_immediate_reorder(self):
        core = TradingPost((0, 0), [BY_ID['post_1'], BY_ID['post_2']], departure_policy=POLICY, occupied_wait_s=0)
        core.order = ['post_1', 'post_2']
        self.assertEqual(core.tick(Observation(0., self.far, occupied_posts={'post_1'})).state, 'REORDER')


class Yield(unittest.TestCase):
    def undocking(self):
        post = BY_ID['post_1']
        core = two_posts()
        ox, oy = post['opening']
        core.state = 'UNDOCK'
        core.undock_start = (ox, oy, post['yaw'])
        return core, post, (ox, oy, post['yaw'])

    def test_undock_holds_for_a_robot_behind(self):
        core, post, pose = self.undocking()
        nx, ny = post['outward']
        behind = Track('other', pose[0] + nx * .5, pose[1] + ny * .5, yaw=post['yaw'], length=.341, width=.28)
        d = core.tick(Observation(0., pose, tracks=[behind]))
        self.assertEqual(d.state, 'YIELD')
        self.assertEqual(d.velocity, (0., 0.))
        self.assertEqual(core.state, 'UNDOCK')                 # resumes where it was
        d = core.tick(Observation(1., pose))
        self.assertEqual(d.state, 'UNDOCK')
        self.assertLess(d.velocity[0], 0.)

    def test_robot_passing_well_clear_does_not_stop_us(self):
        core, post, pose = self.undocking()
        nx, ny = post['outward']
        far = Track('other', pose[0] + nx * 4., pose[1] + ny * 4., length=.341, width=.28)
        self.assertEqual(core.tick(Observation(0., pose, tracks=[far])).state, 'UNDOCK')


class DestinationBehind(unittest.TestCase):
    def test_pulls_clear_then_hands_off_instead_of_waiting(self):
        post = BY_ID['post_1']
        core = two_posts()
        nx, ny = post['outward']
        ox, oy = post['opening']
        # aligned along the post face, the next staging straight behind us
        yaw = math.atan2(nx, -ny)
        core.state = 'DEPART_ALIGN'
        core.departure_flipped = False
        near = (ox + nx * .6, oy + ny * .6, yaw)
        core.departure_destination = (near[0] - math.cos(yaw) * 10, near[1] - math.sin(yaw) * 10, 0.)
        core.departure_pull_start = near
        d = core.tick(Observation(0., near))
        self.assertEqual(d.state, 'DEPART_ALIGN')
        self.assertGreater(d.velocity[0], 0.)
        self.assertEqual(d.result, 'pullout destination is behind')
        clear = (ox + nx * .6 + math.cos(yaw) * 1., oy + ny * .6 + math.sin(yaw) * 1., yaw)
        self.assertGreaterEqual(distance(clear, post['opening']), POLICY['handoff_clearance_m'])
        self.assertEqual(core.tick(Observation(5., clear)).state, 'DEPART_CLEAR_STOP')


if __name__ == '__main__':
    unittest.main()


class CarNight1211(unittest.TestCase):
    """J45 on grass, 2026-12-11: fake fast tracks never block a post; the beep window reaches the reflex stop."""

    def test_track_faster_than_any_robot_does_not_block(self):
        post = BY_ID['post_1']
        x, y = post['opening']
        fast = Track('clutter', x + .3, y + .3, vx=3.15, vy=-1.31, yaw=0., length=.45, width=.09)
        core = two_posts()
        self.assertFalse(core.lane_busy(Observation(0., (0., 0., 0.), tracks=[fast]), post, False))
        slow = Track('robot', x + .3, y + .3, vx=.2, vy=0., yaw=0., length=.34, width=.28)
        self.assertTrue(core.lane_busy(Observation(0., (0., 0., 0.), tracks=[slow]), post, False))

    def test_beep_window_reaches_the_reflex_stop(self):
        self.assertGreaterEqual(trader.BEEP_MAX_M, .10)
        self.assertLess(trader.BEEP_MAX_M, .2032 - (.17 - .225 / 2))  # front wheels still inside the pocket


class DockInsidePocket1211(unittest.TestCase):
    """J45 04:18 12-11: inside the pocket the Trader keeps creeping (no REALIGN) and beeps on the LiDAR fit alone."""

    def test_tag_inside_by_fit_alone(self):
        core = two_posts()
        post = BY_ID['post_1']
        self.assertTrue(core.tag_inside(dict(back_wall_distance_m=.06, lateral_m=.03, yaw_error_rad=.18), post))
        self.assertFalse(core.tag_inside(dict(back_wall_distance_m=.25, lateral_m=.0, yaw_error_rad=.0), post))
        self.assertFalse(core.tag_inside(dict(back_wall_distance_m=.06, lateral_m=.2, yaw_error_rad=.0), post))


class BusyDebounce1211(unittest.TestCase):
    def test_flicker_shorter_than_confirm_does_not_wait(self):
        post = BY_ID['post_1']
        nx, ny = post['outward']
        x, y = post['opening']
        blob = Track('grass', x + nx * 1.5, y + ny * 1.5, vx=0., vy=0., yaw=0., length=.15, width=.05)
        core = two_posts()
        far = (x + nx * 4.5, y + ny * 4.5, post['yaw'])
        self.assertNotEqual(core.tick(Observation(0., far, tracks=[blob])).state, 'WAIT_POST')
        self.assertNotEqual(core.tick(Observation(.5, far, tracks=[blob])).state, 'WAIT_POST')
        self.assertNotEqual(core.tick(Observation(.6, far)).state, 'WAIT_POST')        # gone: debounce resets
        self.assertNotEqual(core.tick(Observation(1.2, far, tracks=[blob])).state, 'WAIT_POST')
        self.assertEqual(core.tick(Observation(2.3, far, tracks=[blob])).state, 'WAIT_POST')  # 1.1 s steady
