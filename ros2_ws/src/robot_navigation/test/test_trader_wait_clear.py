"""wait_clear_m (2026-12-09, default off): with a robot in the pocket, do not wait near staging (its departure path)."""
import json
import math
import os
from pathlib import Path
import unittest
from unittest import mock

from robot_navigation.event_common import Observation, Track
from robot_navigation.trader import TradingPost

ROOT = Path(__file__).resolve().parents[4]
POSTS = json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())
P1, P2 = (next(p for p in POSTS if p['id'] == i) for i in ('post_1', 'post_2'))


def docked(post):
    ox, oy = post['opening']
    return Track('other', ox, oy, yaw=post['yaw'], length=.341, width=.28, seen=0.)


def beside_staging(post, side_m=1.6, out_m=1.0):
    sx, sy, syaw = post['staging']; nx, ny = post['outward']
    return (sx + nx * out_m - ny * side_m, sy + ny * out_m + nx * side_m, syaw)


class WaitClear(unittest.TestCase):
    def core(self, **kw):
        c = TradingPost((0, 0), [P1, P2], **kw)
        c.order = ['post_1', 'post_2']
        return c

    def test_on_by_default_and_off_switch(self):
        with mock.patch.dict(os.environ, {'TRADER_WAIT_CLEAR': ''}):
            self.assertEqual(self.core().wait_clear_m, 3.)        # Friday default (Johnny 2026-12-10)
        with mock.patch.dict(os.environ, {'TRADER_WAIT_CLEAR': 'off'}):
            self.assertIsNone(self.core().wait_clear_m)

    def test_waits_at_the_hold_point_instead_of_beside_staging(self):
        pose = beside_staging(P1)
        obs = Observation(0., pose, occupied_posts={'post_1'}, tracks=[docked(P1)])
        off = self.core(wait_clear_m=None).tick(obs)
        self.assertEqual(off.state, 'WAIT_POST')
        self.assertNotEqual(off.result, 'post occupied, waiting off its departure path')
        c = self.core(wait_clear_m=3.)
        on = c.tick(obs)
        self.assertEqual((on.state, on.result), ('WAIT_POST', 'post occupied, waiting off its departure path'))
        self.assertGreaterEqual(math.dist(on.goal[:2], P1['staging'][:2]), 3.)
        # at the hold point: wait there as before
        at_hold = Observation(.5, on.goal, occupied_posts={'post_1'}, tracks=[docked(P1)])
        self.assertNotEqual(c.tick(at_hold).result, 'post occupied, waiting off its departure path')


if __name__ == '__main__':
    unittest.main()
