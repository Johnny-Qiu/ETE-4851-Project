"""cross_yield (2026-12-10, default off): brake on a routed leg for a robot predicted to cross into us, never for ever."""
import json
import math
import os
from pathlib import Path
import unittest
from unittest import mock

from robot_navigation.event_common import Observation, Track, corners, exterior_gap
from robot_navigation.trader import CROSS_CLEAR_S, CROSS_HOLD_S, TradingPost, cross_yield_setting, turn_rate

ROOT = Path(__file__).resolve().parents[4]
POSTS = json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())


def robot(x, y, vx, vy, moving_for=1., **k):
    return Track('r', x, y, vx=vx, vy=vy, yaw=math.atan2(vy, vx), length=.34, width=.28, moving_for=moving_for, **k)


def obs(now, tracks, v=1., w=0.):
    return Observation(now=now, pose=(0., 0., 0.), tracks=tracks, linear_speed_mps=v, angular_speed_rps=w)


def trader(mode=True):
    return TradingPost((0, 0), POSTS, cross_yield=mode)


# at (1.5, -1.5) driving +y at 1 m/s: meets us (1 m/s along +x) at (1.5, 0) after 1.5 s
CROSSER = robot(1.5, -1.5, 0., 1.)


class CrossYieldTests(unittest.TestCase):
    def state(self, track):
        return trader().tick(obs(0., [track])).state

    def test_default_off_and_env(self):
        with mock.patch.dict(os.environ):
            os.environ.pop('TRADER_CROSS_YIELD', None)
            core = TradingPost((0, 0), POSTS)
            self.assertFalse(core.cross_yield)
            self.assertNotEqual(core.tick(obs(0., [CROSSER])).state, 'CROSS_YIELD')
            for value, want in (('off', False), ('0', False), ('1', True), ('on', True)):
                os.environ['TRADER_CROSS_YIELD'] = value
                self.assertEqual(cross_yield_setting(), want)

    def test_brakes_for_a_crosser_from_either_side(self):
        for side in (-1, 1):
            d = trader().tick(obs(0., [robot(1.5, side * 1.5, 0., -side)]))
            self.assertEqual((d.state, d.velocity, d.goal), ('CROSS_YIELD', (0., 0.), None))

    def test_ignores_what_is_not_a_crossing(self):
        for name, t in (('passes well behind', robot(-1.5, -1.5, 0., 1.)), ('driving away', robot(1.5, 1., 0., 1.)),
                        ('standing', robot(1.5, 0., 0., 0.)), ('slow jitter', robot(1.5, -.3, 0., .2)),
                        ('fresh track', robot(1.5, -1.5, 0., 1., moving_for=.2)),
                        ('post', robot(1.5, -1.5, 0., 1., known_post=True)),
                        ('from behind, our way', robot(-1., 0., 1.5, 0.)), ('oncoming', robot(3., 0., -1., 0.))):
            self.assertNotEqual(self.state(t), 'CROSS_YIELD', name)

    def test_curving_robot_is_predicted_on_its_arc(self):
        """1.6 m to the right, turning left at 0.7 rad/s into our path (mean heading 29 deg off ours): seen only with the turn rate."""
        def run(turn):
            core, states = trader(), []
            for i in range(21):
                t = i * .05
                h = .5 + .35 * bool(turn) + turn * (t - 1.)          # mean over the second 0.5 rad in both cases
                states.append(core.tick(obs(t, [robot(1. + t - 1., -1.6, math.cos(h), math.sin(h))], v=.8)).state)
            return states[-1]
        self.assertEqual(run(.7), 'CROSS_YIELD')
        self.assertNotEqual(run(0.), 'CROSS_YIELD')
        self.assertEqual(turn_rate([(i * .1, .1 * i * .1) for i in range(11)]), 0.)        # 0.1 rad/s = straight
        self.assertAlmostEqual(turn_rate([(i * .1, .6 * i * .1) for i in range(11)]), .6)

    def test_heading_noise_does_not_make_an_oncoming_robot_a_crosser(self):
        """Head-on, velocity direction swinging 0.35 rad in 1 s (tracker noise): the fitted turn alone would cross us."""
        for sign in (-1, 1):
            core, states = trader(), set()
            for i in range(21):
                t = i * .05
                h = math.pi + sign * .35 * (t - .5)
                states.add(core.tick(obs(t, [robot(3.5 - .5 * t, .35 * sign, .5 * math.cos(h), .5 * math.sin(h))])).state)
            self.assertNotIn('CROSS_YIELD', states)

    def test_holds_until_passed_then_goes_on(self):
        """Drive the decisions: with the guard the gap stays open and we arrive; without it the same robot hits us."""
        for mode, hit in ((False, True), (True, False)):
            core, t, x, v, gap = trader(mode), 0., 0., 1., math.inf
            while t < 5.:
                r = robot(1.5, -1.5 + t, 0., 1.)
                o = Observation(now=t, pose=(x, 0., 0.), tracks=[r], linear_speed_mps=v)
                target = 0. if core.tick(o).state == 'CROSS_YIELD' else 1.
                v += max(-.1, min(.1, target - v))                   # 2 m/s^2
                x += v * .05
                gap = min(gap, exterior_gap(corners((x, 0., 0.), .341, .28), corners((r.x, r.y, r.yaw), r.length, r.width)))
                t = round(t + .05, 2)
            self.assertEqual(gap <= 0., hit)
            self.assertGreater(x, 2.5)
        self.assertGreater(gap, .25)
        self.assertEqual((core.cross_holds, core.cross_timeouts), (1, 0))

    def test_never_stuck(self):
        """A track that always looks about to cross: one hold of CROSS_HOLD_S, then we drive."""
        core, t, held = trader(), 0., 0
        while t < 12.:
            held += core.tick(obs(t, [CROSSER], v=0. if 0 < t < CROSS_HOLD_S else 1.)).state == 'CROSS_YIELD'
            t = round(t + .05, 2)
        self.assertAlmostEqual(held * .05, CROSS_HOLD_S, delta=.11)
        self.assertEqual((core.cross_holds, core.cross_timeouts), (1, 1))
        core.tick(obs(t, []))                                        # gone, so the next crosser counts again
        core.tick(obs(t + CROSS_CLEAR_S + .05, []))
        self.assertEqual(core.tick(obs(t + 1., [CROSSER])).state, 'CROSS_YIELD')


if __name__ == '__main__':
    unittest.main()
