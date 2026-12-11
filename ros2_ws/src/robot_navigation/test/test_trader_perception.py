"""No post fit at staging (2026-12-09): DOCK_WAIT_PERCEPTION / STAGE_STOP must not wait for the whole heat.

trader2d realcar car_safe seed 11: the map pose was 1.9 m off, the car believed it was at staging, no post was in
view, and it sat in DOCK_WAIT_PERCEPTION until the heat ended."""
import json
from pathlib import Path
import unittest

from robot_navigation.event_common import Observation
from robot_navigation import trader
from robot_navigation.trader import TradingPost

ROOT = Path(__file__).resolve().parents[4]
POSTS = json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())
BY_ID = {p['id']: p for p in POSTS}
W = trader.PERCEPTION_WAIT_S


def at_staging(post):
    return tuple(post['staging'])


def tag(now, wall=.9):
    return dict(seen=now, back_wall_distance_m=wall, lateral_m=0., yaw_error_rad=0., lidar_clear=True)


class PerceptionTimeout(unittest.TestCase):
    def dock_without_tags(self, core, pid, t0):
        """Stopped exactly on staging with no tag: DOCK, then waiting for perception."""
        pose = at_staging(BY_ID[pid])
        self.assertEqual(core.tick(Observation(t0, pose)).state, 'DOCK_WAIT_PERCEPTION')
        self.assertEqual(core.tick(Observation(t0 + W - .1, pose)).state, 'DOCK_WAIT_PERCEPTION')
        return core.tick(Observation(t0 + W + .1, pose))

    def via_prestage(self, core, pid, now):
        """The forced retry: reach the prestage point, so the run-in to staging starts."""
        wx, wy, wyaw = core.prestage_pose(BY_ID[pid])
        self.assertEqual(core.tick(Observation(now, (wx, wy, wyaw))).goal, at_staging(BY_ID[pid]))

    def test_first_timeout_backs_out_to_prestage(self):
        core = TradingPost((0, 0), [BY_ID['post_4']], prestage_distance_m=2.0)  # prestage default off since 12-11
        d = self.dock_without_tags(core, 'post_4', 0.)
        self.assertEqual(d.state, 'PERCEPTION_TIMEOUT')
        self.assertEqual(d.velocity, (0., 0.))
        # The car believes it is at staging (inside PRESTAGE_SKIP_M), yet the retry runs in from the prestage point.
        d = core.tick(Observation(W + .2, at_staging(BY_ID['post_4'])))
        self.assertEqual((d.state, d.result, d.goal), ('GO_TO_POST', 'prestage', core.prestage_pose(BY_ID['post_4'])))
        # Still believed at staging a second later: keeps backing out instead of docking blind again.
        self.assertEqual(core.tick(Observation(W + 1.2, at_staging(BY_ID['post_4']))).result, 'prestage')
        # Prestage reached: the run-in to staging, then the at-staging DOCK shortcut works again.
        wx, wy, wyaw = core.prestage_pose(BY_ID['post_4'])
        self.assertEqual(core.tick(Observation(W + 9., (wx, wy, wyaw))).goal, at_staging(BY_ID['post_4']))
        self.assertEqual(core.tick(Observation(W + 15., at_staging(BY_ID['post_4']))).state, 'DOCK_WAIT_PERCEPTION')

    def test_without_prestage_the_first_timeout_retries_at_staging(self):
        core = TradingPost((0, 0), [BY_ID['post_4']], prestage_distance_m=None)
        self.assertEqual(self.dock_without_tags(core, 'post_4', 0.).state, 'PERCEPTION_TIMEOUT')
        self.assertIsNone(core.force_prestage)

    def test_second_timeout_moves_the_post_to_the_back(self):
        core = TradingPost((0, 0), [BY_ID['post_1'], BY_ID['post_2']], prestage_distance_m=2.0)
        first = core.order[0]
        self.dock_without_tags(core, first, 0.)
        self.via_prestage(core, first, 15.)
        d = self.dock_without_tags(core, first, 20.)
        self.assertEqual((d.state, d.result), ('REORDER', 'no post fit at staging: post moved to the back'))
        self.assertEqual(core.order[-1], first)

    def test_last_post_is_skipped_after_two_timeouts(self):
        core = TradingPost((0, 0), [BY_ID['post_4']], prestage_distance_m=2.0)  # prestage default off since 12-11
        self.dock_without_tags(core, 'post_4', 0.)
        self.via_prestage(core, 'post_4', 15.)
        d = self.dock_without_tags(core, 'post_4', 20.)
        self.assertEqual((d.state, d.result), ('PERCEPTION_TIMEOUT', 'no post fit at staging: post skipped'))
        self.assertEqual(core.order, [])
        self.assertEqual(core.missed, {'post_4'})
        self.assertEqual(core.tick(Observation(30., at_staging(BY_ID['post_4']))).state, 'EXIT')

    def test_a_fresh_tag_restarts_the_wait(self):
        core = TradingPost((0, 0), [BY_ID['post_4']], prestage_distance_m=2.0)  # prestage default off since 12-11
        pose = at_staging(BY_ID['post_4'])
        core.tick(Observation(0., pose))
        core.tick(Observation(W - 1., pose, tags={'post_4': tag(W - 1.)}))     # a fit arrives: docking starts
        self.assertEqual(core.tick(Observation(W + .1, pose)).state, 'DOCK_WAIT_PERCEPTION')   # the wait restarts here
        self.assertEqual(core.tick(Observation(2 * W, pose)).state, 'DOCK_WAIT_PERCEPTION')
        self.assertEqual(core.tick(Observation(2 * W + .2, pose)).state, 'PERCEPTION_TIMEOUT')

    def test_none_waits_forever(self):
        core = TradingPost((0, 0), [BY_ID['post_4']], perception_wait_s=None)
        pose = at_staging(BY_ID['post_4'])
        for now in (0., W + 1., 400.):
            self.assertEqual(core.tick(Observation(now, pose)).state, 'DOCK_WAIT_PERCEPTION')


if __name__ == '__main__':
    unittest.main()
