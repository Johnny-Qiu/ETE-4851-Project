"""Trader with known Event 4 cinder blocks: prestage shortening, departure turn away from a block, clear exit.

With no obstacles every decision must be exactly the pre-obstacle behaviour (CoppeliaSim-validated)."""
import json
import math
from pathlib import Path
import unittest

from robot_navigation import trader
from robot_navigation.event_common import Observation, distance, wrap
from robot_navigation.parameters import render
from robot_navigation.trader import TradingPost, arc_poses, box_gap, nearest_exit, straight_poses
from robot_navigation.trader_departure import departure_policy

ROOT = Path(__file__).resolve().parents[4]
CONFIG = ROOT / 'ros2_ws/src/robot_navigation/config'
POSTS = json.loads((CONFIG / 'event_posts.json').read_text())
BY_ID = {p['id']: p for p in POSTS}
BLOCK = (.4064, .2032)


def policy():
    geometry = json.loads((ROOT / 'johnny/config/robot_geometry.json').read_text())
    cad = json.loads((ROOT / 'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
    params = render((CONFIG / 'nav2_initial.yaml').read_text(), geometry, cad)
    fp = json.loads(params['local_costmap']['local_costmap']['ros__parameters']['footprint'])
    return departure_policy(geometry, (2 * max(abs(p[0]) for p in fp), 2 * max(abs(p[1]) for p in fp)), POSTS)


POLICY = policy()


def block_at(x, y, yaw=0.):
    return (x, y, yaw, *BLOCK)


def proposal_blocks():
    cfg = json.loads((CONFIG / 'event4_blocks.json').read_text())
    return [(b['x'], b['y'], b['yaw_rad'], cfg['block_size_m']['length'], cfg['block_size_m']['width'])
            for b in cfg['layouts']['proposal']]


def on_axis(post, d):
    """Point d metres beyond staging on the post's outward axis."""
    nx, ny = post['outward']
    x, y, _ = post['staging']
    return x + nx * d, y + ny * d


class Geometry(unittest.TestCase):
    def test_box_gap(self):
        box = (1., 0., math.pi / 2, .4, .2)          # long side along y
        self.assertEqual(box_gap((1., .1), box), 0.)
        self.assertAlmostEqual(box_gap((1.5, 0.), box), .4)   # 0.1 half-width across x
        self.assertAlmostEqual(box_gap((1., .7), box), .5)    # 0.2 half-length along y

    def test_arc_is_a_quarter_turn_of_the_radius(self):
        end = arc_poses((0., 0., 0.), 1, .4, math.pi / 2)[-1]
        self.assertAlmostEqual(end[0], .4, places=6)
        self.assertAlmostEqual(end[1], .4, places=6)
        self.assertAlmostEqual(end[2], math.pi / 2)
        self.assertAlmostEqual(straight_poses((0., 0., math.pi / 2), 1.)[-1][1], 1.)


class NoObstaclesUnchanged(unittest.TestCase):
    def test_prestage_exit_and_departure_are_the_old_ones(self):
        core = TradingPost((0, 0), POSTS, departure_policy=POLICY, prestage_distance_m=2.)
        for post in POSTS:
            nx, ny = post['outward']
            x, y, yaw = post['staging']
            self.assertEqual(core.prestage_pose(post), (x + nx * 2., y + ny * 2., yaw))
        for p in [(0., 0.), (9., 3.), (-12., 1.)]:
            self.assertEqual(core.exit_goal(p), nearest_exit(p))
        self.assertEqual(core.clearance([(0., 0., 0.)]), math.inf)


class Prestage(unittest.TestCase):
    def test_proposal_layout_keeps_the_full_waypoint(self):
        core = TradingPost((0, 0), POSTS, departure_policy=POLICY, prestage_distance_m=2., obstacles=proposal_blocks())
        for post in POSTS:
            self.assertEqual(core.prestage_distance(post), 2.)

    def test_block_on_the_axis_shortens_the_waypoint_clear_of_it(self):
        post = BY_ID['post_1']
        block = block_at(*on_axis(post, 1.9))
        core = TradingPost((0, 0), [post], departure_policy=POLICY, prestage_distance_m=2., obstacles=[block])
        d = core.prestage_distance(post)
        self.assertIsNotNone(d)
        self.assertLess(d, 2.)
        self.assertGreaterEqual(d, trader.PRESTAGE_MIN_M)
        # waypoint and the straight run-in keep the prestage clearance
        nx, ny = post['outward']
        x, y, _ = post['staging']
        run = straight_poses((x, y, math.atan2(ny, nx)), d, .1)
        self.assertGreaterEqual(min(box_gap(p, block) for p in run) - core.body_radius, trader.PRESTAGE_CLEARANCE_M)
        # a longer one would not
        longer = straight_poses((x, y, math.atan2(ny, nx)), d + trader.PRESTAGE_STEP_M, .1)
        self.assertLess(min(box_gap(p, block) for p in longer) - core.body_radius, trader.PRESTAGE_CLEARANCE_M)

    def test_no_clear_waypoint_drives_straight_to_staging(self):
        post = BY_ID['post_1']
        block = block_at(*on_axis(post, .9))                 # inside the shortest (1 m) run-in
        core = TradingPost((0, 0), [post], departure_policy=POLICY, prestage_distance_m=2., obstacles=[block])
        self.assertIsNone(core.prestage_pose(post))
        d = core.tick(Observation(0., (0., 0., 0.)))
        self.assertEqual(d.state, 'GO_TO_POST')
        self.assertEqual(d.result, '')
        self.assertEqual(d.goal, tuple(post['staging']))

    def test_prestage_off_stays_off(self):
        post = BY_ID['post_1']
        core = TradingPost((0, 0), [post], departure_policy=POLICY, prestage_distance_m=None,
                           obstacles=[block_at(*on_axis(post, 1.9))])
        self.assertEqual(core.tick(Observation(0., (0., 0., 0.))).goal, tuple(post['staging']))


class Departure(unittest.TestCase):
    def undocked(self, obstacles):
        """Core stopped at the undock cutoff of post_1 with post_2 next; returns (core, pose)."""
        post = BY_ID['post_1']
        core = TradingPost((0, 0), [post, BY_ID['post_2']], departure_policy=POLICY, obstacles=obstacles)
        core.order = ['post_1', 'post_2']
        nx, ny = post['outward']
        ox, oy = post['opening']
        back = POLICY['reverse_cutoff_m'] + .2
        pose = (ox + nx * back, oy + ny * back, post['yaw'])
        core.state = 'UNDOCK_STOP'
        core.tick(Observation(1., pose))
        return core, pose, core.tick(Observation(1. + POLICY['stopped_hold_s'] + .01, pose))

    def test_turns_toward_the_next_post_when_clear(self):
        core, pose, d = self.undocked([])
        self.assertEqual(d.state, 'DEPART_TURN')
        self.assertFalse(core.departure_flipped)
        preferred = core.departure_direction
        core2, _, _ = self.undocked(proposal_blocks())
        self.assertEqual(core2.departure_direction, preferred)
        self.assertFalse(core2.departure_flipped)

    def test_block_on_the_preferred_sweep_flips_the_turn(self):
        core, pose, _ = self.undocked([])
        preferred = core.departure_direction
        end = arc_poses(pose, preferred, POLICY['turn_radius_m'], POLICY['turn_angle_rad'])[-1]
        pulled = straight_poses(end, POLICY['tangent_distance_m'])[-1]
        block = block_at(pulled[0] + .25 * math.cos(end[2]), pulled[1] + .25 * math.sin(end[2]), end[2])
        core, pose, d = self.undocked([block])
        self.assertEqual(d.state, 'DEPART_TURN')
        self.assertTrue(core.departure_flipped)
        self.assertEqual(core.departure_direction, -preferred)
        self.assertLess(d.velocity[1] * preferred, 0.)                 # turning the other way
        # turn done -> stop -> pull -> straight past the post's clearance -> hand off to Nav2
        turned = arc_poses(pose, -preferred, POLICY['turn_radius_m'], POLICY['turn_angle_rad'])[-1]
        self.assertEqual(core.tick(Observation(9., turned, linear_speed_mps=.08)).state, 'DEPART_STOP')
        core.tick(Observation(9.04, turned))
        self.assertEqual(core.tick(Observation(9.04 + POLICY['stopped_hold_s'] + .01, turned)).state, 'DEPART_PULL')
        short = straight_poses(turned, POLICY['tangent_distance_m'])[-1]
        post = BY_ID['post_1']
        if distance(short, post['opening']) < POLICY['handoff_clearance_m']:
            d = core.tick(Observation(12., short, linear_speed_mps=.2))
            self.assertEqual(d.state, 'DEPART_ALIGN')
            self.assertEqual(d.velocity[1], 0.)
        far = straight_poses(turned, POLICY['tangent_distance_m'] + trader.DEPART_EXTRA_PULL_M)[-1]
        self.assertEqual(core.tick(Observation(14., far, linear_speed_mps=.2)).state, 'DEPART_CLEAR_STOP')
        core.tick(Observation(14.04, far))
        done = core.tick(Observation(14.04 + POLICY['stopped_hold_s'] + .01, far))
        self.assertEqual(done.state, 'DEPART_COMPLETE')
        self.assertEqual(core.order, ['post_2'])

    def test_flipped_sweep_is_clearer_than_the_blocked_one(self):
        core, pose, _ = self.undocked([])
        preferred = core.departure_direction
        end = arc_poses(pose, preferred, POLICY['turn_radius_m'], POLICY['turn_angle_rad'])[-1]
        block = block_at(end[0], end[1], end[2])
        core, pose, _ = self.undocked([block])
        dest = core.departure_destination
        self.assertGreater(core.departure_clearance(pose, -preferred, dest, True),
                           core.departure_clearance(pose, preferred, dest, False))


class Exit(unittest.TestCase):
    def test_exit_avoids_a_block_on_the_nearest_boundary_run(self):
        p = (12., 2.)
        core = TradingPost((0, 0), POSTS, departure_policy=POLICY, obstacles=[block_at(13.5, 2., math.pi / 2)])
        goal = core.exit_goal(p)
        self.assertNotEqual(goal, nearest_exit(p))
        self.assertAlmostEqual(abs(wrap(goal[2])), math.pi / 2)      # next nearest: north or south boundary


if __name__ == '__main__':
    unittest.main()
