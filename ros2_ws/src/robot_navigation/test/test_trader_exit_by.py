"""exit_by (TRADER_EXIT_BY, default off): before the next post, skip the rest and exit when one more trade plus the exit
would end after the heat (Event 4 = 3:00; the car's Trader had no time limit and kept docking)."""
import json
import math
import os
from pathlib import Path
import unittest
from unittest import mock

from robot_navigation import trader
from robot_navigation.event_common import Observation
from robot_navigation.trader import TradingPost

ROOT = Path(__file__).resolve().parents[4]
POSTS = json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())


class ExitBy(unittest.TestCase):
    def core(self, exit_by):
        c = TradingPost((0, 0), POSTS[:2], exit_by_s=exit_by)
        c.order = [POSTS[0]['id'], POSTS[1]['id']]
        return c

    def test_default_off(self):
        with mock.patch.dict(os.environ, {'TRADER_EXIT_BY': ''}):
            self.assertIsNone(trader.exit_by_setting())
            self.assertIsNone(TradingPost((0, 0), POSTS[:1]).exit_by_s)
        with mock.patch.dict(os.environ, {'TRADER_EXIT_BY': '180'}):
            self.assertEqual(TradingPost((0, 0), POSTS[:1]).exit_by_s, 180.)

    def test_early_in_the_heat_keeps_trading(self):
        out = self.core(180.).tick(Observation(20., (0., 0., 0.)))
        self.assertEqual(out.state, 'GO_TO_POST')

    def test_late_skips_the_rest_and_exits(self):
        c = self.core(180.)
        out = c.tick(Observation(150., (0., 0., 0.)))     # ~11 m to staging + 26 s trade + ~6.6 m exit at 0.7 m/s: too late
        self.assertEqual(out.state, 'EXIT')
        self.assertEqual(c.order, [])
        self.assertEqual(c.late_skips, 2)
        self.assertEqual(c.skipped, {POSTS[0]['id'], POSTS[1]['id']})
        self.assertFalse(out.geofence)

    def test_near_the_opening_the_trade_is_finished(self):
        c = self.core(180.)
        ox, oy = POSTS[0]['opening']; nx, ny = POSTS[0]['outward']
        pose = (ox + 1.5 * nx, oy + 1.5 * ny, math.atan2(-ny, -nx))     # 1.5 m out, facing in: an EXIT from here stalls
        self.assertTrue(c.too_late(Observation(175., pose)))
        self.assertNotEqual(c.tick(Observation(175., pose)).state, 'EXIT')
        self.assertEqual(c.order[0], POSTS[0]['id'])

    def test_measured_trade_cycles_replace_the_18_s(self):
        c = self.core(180.)
        self.assertEqual(c.trade_cycle_s(), trader.TRADE_CYCLE_FIRST_S)   # 26 s until a cycle is measured
        c.cycles = [26., 25.6]                       # CoppeliaSim E4N: 25.5-26 s per trade
        self.assertAlmostEqual(c.trade_cycle_s(), 25.8)
        c.cycles = [12.]
        self.assertEqual(c.trade_cycle_s(), trader.TRADE_CYCLE_S)     # never below the 18 s floor
        c.cycles = [90.]
        self.assertEqual(c.trade_cycle_s(), trader.TRADE_CYCLE_MAX_S)
        pose = (0., 0., 0.)
        c.cycles = [18.]
        t_ok = next(t for t in range(100, 180) if c.too_late(Observation(float(t), pose)))
        c.cycles = [26.]
        t_slow = next(t for t in range(100, 180) if c.too_late(Observation(float(t), pose)))
        self.assertEqual(t_ok - t_slow, 8)          # a slower car decides 8 s earlier

    def test_off_never_skips(self):
        c = self.core(None)
        self.assertEqual(c.tick(Observation(170., (0., 0., 0.))).state, 'GO_TO_POST')

    def test_a_started_dock_is_finished(self):
        c = self.core(180.)
        c.state = 'DOCK'
        self.assertNotEqual(c.tick(Observation(178., (0., 0., 0.))).state, 'EXIT')


if __name__ == '__main__':
    unittest.main()
