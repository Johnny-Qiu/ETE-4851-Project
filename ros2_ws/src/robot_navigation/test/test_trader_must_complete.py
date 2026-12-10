"""must_complete (2026-12-09, default off): all trades before the exit. The last post never ends in ATTEMPTED + exit
while the clock leaves the exit time; a perception-skipped post is re-queued once."""
import json
import os
from pathlib import Path
import unittest
from unittest import mock

from robot_navigation.event_common import Observation, Track
from robot_navigation import trader
from robot_navigation.trader import TradingPost

ROOT = Path(__file__).resolve().parents[4]
POSTS = json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())
BY_ID = {p['id']: p for p in POSTS}
POST4 = BY_ID['post_4']
W = trader.PERCEPTION_WAIT_S


def last_post_blocked(core, now):
    sx, sy, syaw = POST4['staging']
    return core.tick(Observation(now, (sx, sy, syaw), occupied_posts={'post_4'}, tracks=[Track('r', sx + .45, sy, yaw=syaw)]))


class MustComplete(unittest.TestCase):
    def test_off_by_default_and_env_switch(self):
        with mock.patch.dict(os.environ, {'TRADER_MUST_COMPLETE': ''}):
            self.assertFalse(TradingPost((0, 0), [POST4]).must_complete)
        with mock.patch.dict(os.environ, {'TRADER_MUST_COMPLETE': '1'}):
            self.assertTrue(TradingPost((0, 0), [POST4]).must_complete)

    def test_last_post_occupied_waits_instead_of_attempted(self):
        off = TradingPost((0, 0), [POST4], occupied_wait_s=0, must_complete=False)
        self.assertEqual(last_post_blocked(off, 10.).state, 'ATTEMPTED')
        on = TradingPost((0, 0), [POST4], occupied_wait_s=0, must_complete=True)
        d = last_post_blocked(on, 10.)
        self.assertIn(d.state, ('WAIT_POST', 'YIELD'))      # stopped (tick() labels a stop beside a robot YIELD)
        self.assertEqual(d.velocity, (0., 0.))
        self.assertEqual(on.must_complete_waits, 1)
        self.assertEqual(on.order, ['post_4'])
        self.assertFalse(on.attempted)
        # free again: the normal run-in resumes (no ATTEMPTED, no exit)
        sx, sy, syaw = POST4['staging']
        self.assertNotIn(on.tick(Observation(11., (sx, sy, syaw))).state, ('ATTEMPTED', 'EXIT'))

    def test_gives_up_when_only_the_exit_time_is_left(self):
        on = TradingPost((0, 0), [POST4], occupied_wait_s=0, must_complete=True, must_complete_until_s=60.)
        self.assertEqual(last_post_blocked(on, 59.).state, 'ATTEMPTED')     # staging -> boundary + 10 s > 1 s left
        on = TradingPost((0, 0), [POST4], occupied_wait_s=0, must_complete=True, time_limit=200.)
        self.assertIn(last_post_blocked(on, 100.).state, ('WAIT_POST', 'YIELD'))   # the heat limit wins over the default
        self.assertFalse(on.attempted)

    def test_perception_skipped_post_is_requeued_once(self):
        core = TradingPost((0, 0), [POST4], must_complete=True)
        pose = tuple(POST4['staging'])
        t = 0.
        results = []
        for _ in range(6):                       # dock at staging without a tag, time out, repeat
            core.tick(Observation(t, pose))
            d = core.tick(Observation(t + W + .1, pose))
            results.append(d.result)
            if core.force_prestage:             # the forced retry runs in from the prestage point
                core.tick(Observation(t + W + 1., core.prestage_pose(POST4)))
            t += 2 * W + 5
            if not core.order:
                break
        self.assertIn('no post fit at staging: re-queued once (must_complete)', results)
        self.assertEqual(results[-1], 'no post fit at staging: post skipped')
        self.assertEqual(results.count('no post fit at staging: re-queued once (must_complete)'), 1)
        self.assertEqual(core.missed, {'post_4'})


if __name__ == '__main__':
    unittest.main()
