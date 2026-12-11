"""TRADER_BLIND_DOCK (2026-12-11): no post fit at staging -> straight in, beep when the LiDAR stop holds at the wall.

Event 4 08:14 run: 12 s without a post fit at post_1's staging, then the car drove ~0.65 m straight into the pocket and
the safety stop held it 2-7 cm from the back wall (front wheels inside), but it never beeped."""
import json
import math
from pathlib import Path
import unittest
from unittest import mock

from robot_navigation.event_common import Observation
from robot_navigation import trader
from robot_navigation.trader import TradingPost

ROOT = Path(__file__).resolve().parents[4]
POSTS = {p['id']: p for p in json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())}
W = trader.PERCEPTION_WAIT_S
P = POSTS['post_1']


def inward(pose, m):
    nx, ny = P['outward']
    return (pose[0] - nx * m, pose[1] - ny * m, pose[2])


def core(on=True):
    with mock.patch.dict('os.environ', {'TRADER_BLIND_DOCK': '1' if on else ''}):
        return TradingPost((0, 0), [P], prestage_distance_m=None)


def to_timeout(c):
    s = tuple(P['staging'])
    assert c.tick(Observation(0., s)).state == 'DOCK_WAIT_PERCEPTION'
    return c.tick(Observation(W + .1, s))


class BlindDock(unittest.TestCase):
    def test_off_keeps_the_normal_timeout(self):
        self.assertEqual(to_timeout(core(False)).state, 'PERCEPTION_TIMEOUT')

    def test_creeps_in_and_beeps_at_the_wall_then_undocks(self):
        c = core()
        d = to_timeout(c)
        self.assertEqual(d.state, 'BLIND_DOCK')
        self.assertGreater(d.velocity[0], 0)
        s = tuple(P['staging'])
        d = c.tick(Observation(W + 2, inward(s, .4)))
        self.assertEqual(d.state, 'BLIND_DOCK')                       # moving, no stop yet
        d = c.tick(Observation(W + 6, inward(s, .78), blocked_for=.6))  # held at the back wall
        self.assertEqual((d.state, d.beep_s), ('BEEP', .5))
        self.assertEqual(c.tick(Observation(W + 6.3, inward(s, .78))).state, 'BEEP')
        d = c.tick(Observation(W + 6.7, inward(s, .78)))
        self.assertIn('post_1', c.visited)
        self.assertEqual(d.velocity[0] < 0 or d.state.startswith('UNDOCK'), True)

    def test_early_stop_is_not_the_wall_no_beep_backs_out(self):
        c = core()
        to_timeout(c)
        s = tuple(P['staging'])
        d = c.tick(Observation(W + 2, inward(s, .2), blocked_for=.6))   # something 0.2 m in: not the back wall
        self.assertEqual(d.state, 'BLIND_ABORT')
        self.assertEqual(d.beep_s, 0.)
        d = c.tick(Observation(W + 2.1, inward(s, .2)))
        self.assertEqual(d.state, 'BLIND_ABORT')
        self.assertLess(d.velocity[0], 0)
        self.assertNotIn('post_1', c.visited)

    def test_no_wall_within_max_aborts(self):
        c = core()
        to_timeout(c)
        d = c.tick(Observation(W + 9, inward(tuple(P['staging']), 1.05)))
        self.assertEqual(d.state, 'BLIND_ABORT')

    def test_not_at_staging_or_wrong_heading_uses_the_normal_timeout(self):
        c = core()
        s = tuple(P['staging'])
        far = (s[0] + .6, s[1] + .6, s[2])
        c.state = 'DOCK'
        self.assertEqual(c.tick(Observation(0., far)).state, 'DOCK_WAIT_PERCEPTION')
        self.assertEqual(c.tick(Observation(W + .1, far)).state, 'PERCEPTION_TIMEOUT')
        c = core()
        turned = (s[0], s[1], s[2] + math.radians(30))
        c.state = 'DOCK'
        c.tick(Observation(0., turned))
        self.assertEqual(c.tick(Observation(W + .1, turned)).state, 'PERCEPTION_TIMEOUT')

    def test_only_once_per_post(self):
        c = core()
        to_timeout(c)
        c.tick(Observation(W + 2, inward(tuple(P['staging']), .2), blocked_for=.6))
        self.assertIn('post_1', c.blind_tried)


if __name__ == '__main__':
    unittest.main()
