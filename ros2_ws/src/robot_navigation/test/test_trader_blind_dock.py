"""TRADER_BLIND_DOCK (2026-12-11): no post fit at staging -> straight in, beep when the LiDAR stop holds at the wall.

Event 4 08:14 run: 12 s without a post fit at post_1's staging, then the car drove ~0.65 m straight into the pocket and
the safety stop held it 2-7 cm from the back wall (front wheels inside), but it never beeped. 11:13 run: a post-fit
correction swung the map heading 36 deg mid-dock and the old map heading hold steered into the arm, so the dock now
goes dead straight and measures travel from wheel speed, not the map."""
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
S = tuple(P['staging'])


def core(on=True):
    with mock.patch.dict('os.environ', {'TRADER_BLIND_DOCK': '1' if on else ''}):
        return TradingPost((0, 0), [P], prestage_distance_m=None)


def to_timeout(c):
    assert c.tick(Observation(0., S)).state == 'DOCK_WAIT_PERCEPTION'
    return c.tick(Observation(W + .1, S))


def drive(c, t0, seconds, v, pose=S, blocked=0., step=.2):
    """Tick every `step` s with wheel speed v; returns (time, last decision)."""
    t, d = t0, None
    for _ in range(int(round(seconds / step))):
        t += step
        d = c.tick(Observation(t, pose, linear_speed_mps=v, blocked_for=blocked))
    return t, d


class BlindDock(unittest.TestCase):
    def test_off_keeps_the_normal_timeout(self):
        self.assertEqual(to_timeout(core(False)).state, 'PERCEPTION_TIMEOUT')

    def test_creeps_straight_in_and_beeps_at_the_wall_then_undocks(self):
        c = core()
        d = to_timeout(c)
        self.assertEqual(d.state, 'BLIND_DOCK')
        self.assertEqual(d.velocity, (trader.DOCK_MPS, 0.))
        t, d = drive(c, W + .1, 3., .2)                     # 0.6 m in, moving
        self.assertEqual(d.state, 'BLIND_DOCK')
        self.assertEqual(d.velocity[1], 0.)                  # never a steering command
        t, d = drive(c, t, .2, 0., blocked=.6)              # held at the back wall: beeps on the first held tick
        self.assertEqual((d.state, d.beep_s), ('BEEP', .5))
        t, d = drive(c, t, .2, 0.)
        self.assertEqual(d.state, 'BEEP')
        drive(c, t, .6, 0.)
        self.assertIn('post_1', c.visited)

    def test_map_jump_mid_dock_does_not_steer_or_count_as_travel(self):
        c = core()
        to_timeout(c)
        jumped = (S[0] - 1.5, S[1] - 1.5, S[2] + math.radians(36))   # map says 2 m further in and 36 deg off
        t, d = drive(c, W + .1, .4, .2, pose=jumped)
        self.assertEqual(d.state, 'BLIND_DOCK')
        self.assertEqual(d.velocity, (trader.DOCK_MPS, 0.))
        self.assertLess(c.blind_went, .2)                     # 0.08 m by the wheels, not 2 m by the map

    def test_early_stop_is_not_the_wall_no_beep_backs_out_the_same_way(self):
        c = core()
        to_timeout(c)
        t, _ = drive(c, W + .1, 1., .2)                      # 0.2 m in
        t, d = drive(c, t, .6, 0., blocked=.6)               # held: not the back wall
        self.assertEqual(d.state, 'BLIND_ABORT')
        self.assertEqual(d.beep_s, 0.)
        t, d = drive(c, t, .2, 0.)
        self.assertEqual(d.state, 'BLIND_ABORT')
        self.assertLess(d.velocity[0], 0)
        t, d = drive(c, t, 2., -.1)                          # backs out ~0.2 m, then hands back
        self.assertNotEqual(d.state, 'BLIND_ABORT')
        self.assertNotIn('post_1', c.visited)

    def test_no_wall_within_max_aborts(self):
        c = core()
        to_timeout(c)
        t, d = drive(c, W + .1, 5.4, .2)                     # 1.08 m with no stop
        self.assertEqual(d.state, 'BLIND_ABORT')

    def test_not_at_staging_or_wrong_heading_uses_the_normal_timeout(self):
        c = core()
        far = (S[0] + .6, S[1] + .6, S[2])
        c.state = 'DOCK'
        self.assertEqual(c.tick(Observation(0., far)).state, 'DOCK_WAIT_PERCEPTION')
        self.assertEqual(c.tick(Observation(W + .1, far)).state, 'PERCEPTION_TIMEOUT')
        c = core()
        turned = (S[0], S[1], S[2] + math.radians(30))
        c.state = 'DOCK'
        c.tick(Observation(0., turned))
        self.assertEqual(c.tick(Observation(W + .1, turned)).state, 'PERCEPTION_TIMEOUT')

    def test_only_once_per_post(self):
        c = core()
        to_timeout(c)
        self.assertIn('post_1', c.blind_tried)


if __name__ == '__main__':
    unittest.main()
