"""rear guard (2026-12-10, default off; planner rule: never reverse toward a robot behind, stuck beats a DQ): the rear
camera holds a reverse while a robot is close behind; stale / no detector output = today's behaviour."""
import json
import math
import os
from pathlib import Path
import unittest
from unittest import mock

from robot_navigation.event_common import Decision, Observation
from robot_navigation.trader import REAR_HOLD_M, TradingPost

ROOT = Path(__file__).resolve().parents[4]
POSTS = json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())


class RearHold(unittest.TestCase):
    def core(self, hold=3., decision=None):
        c = TradingPost((0, 0), POSTS[:1], rear_hold_s=hold)
        c._tick = lambda o: decision or Decision('UNDOCK', velocity=(-.08, 0.))
        c.yield_needed = lambda o, v: False
        return c

    def obs(self, t, gap):
        return Observation(now=t, pose=(0., 0., 0.), rear_robot_m=gap)

    def run_ticks(self, c, gaps, dt=.04, t0=10.):
        return [c.tick(self.obs(t0 + i * dt, g)) for i, g in enumerate(gaps)]

    def test_off_by_default(self):
        with mock.patch.dict(os.environ, {'TRADER_REAR_HOLD_S': ''}):
            self.assertEqual(TradingPost((0, 0), POSTS[:1]).rear_hold_s, 0.)
        with mock.patch.dict(os.environ, {'TRADER_REAR_HOLD_S': '3'}):
            self.assertEqual(TradingPost((0, 0), POSTS[:1]).rear_hold_s, 3.)
        c = self.core(hold=0.)
        self.assertEqual(c.tick(self.obs(0., .2)).state, 'UNDOCK')            # off: reverses into a seen robot as today

    def test_holds_for_a_robot_close_behind_then_goes_when_it_leaves(self):
        c = self.core()
        ds = self.run_ticks(c, [.3] * 25 + [math.inf] * 40)                   # 1 s seen, then clear
        self.assertTrue(all(d.state == 'REAR_HOLD' and d.velocity == (0., 0.) for d in ds[:55]))   # clear for 1.2 s first
        self.assertTrue(all(d.state == 'UNDOCK' and d.velocity == (-.08, 0.) for d in ds[56:]))

    def test_one_missed_frame_is_not_gone(self):
        c = self.core(hold=10.)
        ds = self.run_ticks(c, ([.15] * 12 + [math.inf] * 12) * 10)         # 20 % misses at 2 Hz-ish: never released
        self.assertTrue(all(d.velocity == (0., 0.) for d in ds))
        self.assertEqual((c.rear_holds, c.rear_hold_timeouts), (1, 0))

    def test_never_reverses_toward_a_robot_that_never_leaves(self):
        for gap in (.10, .15, .30, .55):
            c = self.core(hold=10.)
            ds = self.run_ticks(c, [gap] * 1000)                                 # 40 s parked behind us
            self.assertTrue(all(d.state == 'REAR_HOLD' and d.velocity == (0., 0.) for d in ds), gap)
            self.assertEqual(c.rear_hold_timeouts, 1)                            # counted once, still held

    def test_env_switches_it_on(self):
        with mock.patch.dict(os.environ, {'TRADER_REAR_HOLD_S': '10'}):
            c = TradingPost((0, 0), POSTS[:1])
        self.assertEqual(c.rear_hold_s, 10.)

    def test_no_or_stale_detector_output_is_todays_behaviour(self):
        c = self.core()
        self.assertTrue(all(d.state == 'UNDOCK' for d in self.run_ticks(c, [None] * 10)))
        self.assertTrue(all(d.state == 'UNDOCK' for d in self.run_ticks(c, [REAR_HOLD_M + .01] * 10)))   # far enough
        self.assertEqual(c.rear_holds, 0)

    def test_forward_moves_are_never_held_and_each_reverse_is_held_again(self):
        fwd = self.core(decision=Decision('DEPART_PULL', velocity=(.25, 0.)))
        self.assertEqual(fwd.tick(self.obs(0., .1)).state, 'DEPART_PULL')
        c = self.core()
        self.run_ticks(c, [.2] * 100)                                          # first reverse: budget used up
        c._tick = lambda o: Decision('UNDOCK_STOP', velocity=(0., 0.))
        c.tick(self.obs(20., .2))                                              # the reverse ends
        c._tick = lambda o: Decision('UNDOCK', velocity=(-.08, 0.))
        self.assertEqual(c.tick(self.obs(30., .2)).state, 'REAR_HOLD')         # next reverse: held again
        self.assertEqual(c.rear_holds, 2)

if __name__ == '__main__':
    unittest.main()
