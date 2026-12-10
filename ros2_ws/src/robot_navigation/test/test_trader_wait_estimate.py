"""wait_estimate (2026-12-09, default off): wait for a busy post only while the occupant's expected remaining time
is below the extra cost of reordering; never past occupied_wait_s."""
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


def docked(post, t0=0.):
    ox, oy = post['opening']
    return Track('other', ox, oy, yaw=post['yaw'], length=.341, width=.28, seen=t0)


def core(**kw):
    c = TradingPost((0, 0), [BY_ID['post_1'], BY_ID['post_2'], BY_ID['post_3'], BY_ID['post_4']], **kw)
    c.order = ['post_1', 'post_2', 'post_3', 'post_4']
    return c


class WaitEstimate(unittest.TestCase):
    def test_off_by_default(self):
        with mock.patch.dict(os.environ, {'TRADER_WAIT_ESTIMATE': ''}):
            self.assertFalse(core().wait_estimate)
        with mock.patch.dict(os.environ, {'TRADER_WAIT_ESTIMATE': '1'}):
            self.assertTrue(core().wait_estimate)

    def test_reorder_cost_positive_and_inf_at_the_last_post(self):
        c = core()
        o = Observation(0., (*BY_ID['post_1']['staging'][:2], 0.))
        self.assertGreater(c.reorder_cost(o), 0.)
        c.order = ['post_4']
        self.assertEqual(c.reorder_cost(o), float('inf'))

    def test_docked_robot_wait_counts_down_from_other_trade_s(self):
        c = core(wait_estimate=True)
        post = BY_ID['post_1']
        o = Observation(10., (*post['staging'][:2], 0.), occupied_posts={'post_1'}, tracks=[docked(post, 10.)])
        c.lane_robot_since = 4.
        self.assertAlmostEqual(c.expected_wait(o, post), trader.OTHER_TRADE_S - 6. + trader.RESUME_CLEAR_S)
        c.lane_robot_since = -100.
        self.assertAlmostEqual(c.expected_wait(o, post), trader.RESUME_CLEAR_S)   # overdue: about to leave

    def test_approaching_robot_adds_its_travel(self):
        c = core(wait_estimate=True)
        post = BY_ID['post_1']
        ox, oy = post['opening']; nx, ny = post['outward']
        far = Track('other', ox + nx * 6., oy + ny * 6., vx=-nx, vy=-ny, seen=0.)
        e = c.expected_wait(Observation(0., (0., 0., 0.), tracks=[far]), post)
        self.assertAlmostEqual(e, 6. + trader.OTHER_TRADE_S + trader.RESUME_CLEAR_S, places=6)

    def test_gives_up_and_reorders_when_the_wait_exceeds_the_reorder_cost(self):
        post = BY_ID['post_1']
        sx, sy, syaw = post['staging']
        for est, other_s, expect in ((False, 1000., 'WAIT_POST'), (True, 1000., 'REORDER'), (True, 0., 'WAIT_POST')):
            c = core(wait_estimate=est, other_trade_s=other_s)
            o = Observation(0., (sx + 3., sy + 3., syaw), occupied_posts={'post_1'}, tracks=[docked(post)])
            d = c.tick(o)
            if d.state != 'REORDER':
                d = c.tick(Observation(.1, (sx + 3., sy + 3., syaw), occupied_posts={'post_1'}, tracks=[docked(post, .1)]))
            self.assertEqual(d.state if d.state == 'REORDER' else 'WAIT_POST', expect, (est, other_s, d))


if __name__ == '__main__':
    unittest.main()
