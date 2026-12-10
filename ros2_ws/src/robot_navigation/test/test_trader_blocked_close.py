"""blocked_close (TRADER_BLOCKED_CLOSE, default off): a robot docked in our last post all heat. Without it the goal is
staging, ~0.49 m from that robot, and the 0.35 m attempt never fires (trader2d stuck-post bench: 450 s timeouts)."""
import json
import math
from pathlib import Path
import unittest

from robot_navigation.events import TradingPost, Observation, Track
from robot_navigation import trader
from test_trader_traffic import POLICY

ROOT = Path(__file__).resolve().parents[4]
POSTS = json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())


class BlockedClose(unittest.TestCase):
    def setUp(self):
        self.p = p = POSTS[0]
        nx, ny = p['outward']
        ox, oy = p['opening']
        self.robot = Track('robot', ox - nx * .01, oy - ny * .01, seen=0., yaw=p['staging'][2], length=.341, width=.28)
        self.staging = tuple(p['staging'])

    def obs(self, now, d_out=0., blocked_for=0.):
        """Car on the staging axis, d_out metres in from staging, robot docked in the pocket."""
        nx, ny = self.p['outward']
        x, y, yaw = self.staging
        self.robot.seen = now
        return Observation(now, (x - nx * d_out, y - ny * d_out, yaw), occupied_posts={self.p['id']}, tracks=[self.robot],
                           blocked_for=blocked_for)

    def waited(self, close):
        t = TradingPost((0, 0), [self.p], blocked_close=close, departure_policy=POLICY)
        self.assertEqual(t.tick(self.obs(10)).state, 'WAIT_POST')
        return t, 10 + t.occupied_wait_s + .1

    def test_off_is_todays_behaviour_goal_staging_no_attempt(self):
        t, now = self.waited(None)
        out = t.tick(self.obs(now))
        self.assertEqual(out.state, 'GO_TO_POST')
        self.assertEqual(tuple(round(v, 6) for v in out.goal), tuple(round(v, 6) for v in self.staging))
        self.assertEqual(t.order, [self.p['id']])

    def test_creep_to_gate_beep_then_leave_like_after_a_trade(self):
        t, now = self.waited(.1)
        out = t.tick(self.obs(now))
        self.assertEqual(out.velocity, (.1, 0.))
        self.assertEqual(out.result, 'blocked post: closing to the robot')
        out = t.tick(self.obs(now + 1, d_out=.2))        # gap now < 0.35 m
        self.assertEqual(out.result, 'blocked_attempt_not_trade')
        self.assertEqual(out.beep_s, .5)
        self.assertFalse(t.visited)
        self.assertIn(self.p['id'], t.attempted)
        self.assertEqual(t.order, [self.p['id']])        # popped by DEPART_CLEAR_STOP, as after a trade
        for k in range(1, 5):                            # still through the whole 0.5 s beep
            held = t.tick(self.obs(now + 1 + k * .1, d_out=.2))
            self.assertEqual((held.state, held.velocity), ('ATTEMPTED', (0., 0.)))
        back = t.tick(self.obs(now + 1.5, d_out=.2))     # then the trade's undock: straight back, away from the robot
        self.assertEqual(back.state, 'UNDOCK')
        self.assertLess(back.velocity[0], 0.)
        self.assertEqual(t.tick(self.obs(now + 4, d_out=.2 - POLICY['reverse_cutoff_m'] - .01)).state, 'UNDOCK_STOP')
        self.assertEqual(t.order, [self.p['id']])

    def test_no_departure_policy_keeps_todays_exit(self):
        t = TradingPost((0, 0), [self.p], blocked_close=.1)
        t.tick(self.obs(10))
        now = 10 + t.occupied_wait_s + .1
        t.tick(self.obs(now))
        self.assertEqual(t.tick(self.obs(now + 1, d_out=.2)).result, 'blocked_attempt_not_trade')
        self.assertEqual(t.order, [])

    def test_reflex_stop_beeps_where_we_are(self):
        t, now = self.waited(.1)
        t.tick(self.obs(now))
        out = t.tick(self.obs(now + .5, d_out=.02, blocked_for=.5))
        self.assertEqual(out.result, 'blocked_attempt_not_trade')

    def test_backstop_beeps_after_blocked_close_s(self):
        t, now = self.waited(.1)
        t.tick(self.obs(now))
        self.assertEqual(t.tick(self.obs(now + 1, d_out=.02)).result, 'blocked post: closing to the robot')
        self.assertEqual(t.tick(self.obs(now + trader.BLOCKED_CLOSE_S + .1, d_out=.02)).result, 'blocked_attempt_not_trade')

    def two_posts(self):
        t = TradingPost((0, 0), [self.p, POSTS[1]], blocked_close=.1, departure_policy=POLICY)
        t.order = [self.p['id'], POSTS[1]['id']]
        return t

    def test_close_early_stuck_robot_at_a_middle_post_attempt_then_next_post(self):
        t = self.two_posts()
        self.assertEqual(t.tick(self.obs(10)).state, 'WAIT_POST')
        for k in range(1, 25):                           # robot still for the whole 25 s wait
            t.tick(self.obs(10 + k))
        out = t.tick(self.obs(10 + t.occupied_wait_s + .1))
        self.assertNotEqual(out.state, 'REORDER')
        self.assertEqual(out.result, 'blocked post: closing to the robot')
        out = t.tick(self.obs(37, d_out=.2))
        self.assertEqual(out.result, 'blocked_attempt_not_trade')
        self.assertEqual(t.early_attempts, 1)
        self.assertEqual(t.order, [self.p['id'], POSTS[1]['id']])   # the departure pops it, then the next post
        self.assertEqual(t.state, 'UNDOCK')

    def test_close_early_robot_that_moved_keeps_the_reorder(self):
        t = self.two_posts()
        t.tick(self.obs(10))
        for k in range(1, 25):
            if k == 15:                                  # it shuffled 0.15 m: stillness clock restarts (10 s < 20 s)
                self.robot.x += .15 * self.p['outward'][0]
                self.robot.y += .15 * self.p['outward'][1]
            t.tick(self.obs(10 + k))
        self.assertEqual(t.tick(self.obs(10 + t.occupied_wait_s + .1)).state, 'REORDER')

    def test_close_off_keeps_the_reorder(self):
        t = TradingPost((0, 0), [self.p, POSTS[1]], blocked_close=None, departure_policy=POLICY)
        t.order = [self.p['id'], POSTS[1]['id']]
        t.tick(self.obs(10))
        for k in range(1, 25):
            t.tick(self.obs(10 + k))
        self.assertEqual(t.tick(self.obs(10 + t.occupied_wait_s + .1)).state, 'REORDER')

    def test_env_default_off(self):
        self.assertIsNone(trader.blocked_close_setting())


if __name__ == '__main__':
    unittest.main()
