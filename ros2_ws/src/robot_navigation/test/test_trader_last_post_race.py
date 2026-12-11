"""last_post_race (2026-12-09, default off): at the last post, beat a slower incoming robot to staging, or keep
waiting beside an occupied post instead of the blocked attempt + exit."""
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
POST4 = next(p for p in POSTS if p['id'] == 'post_4')


def incoming(dist_m, speed):
    """A robot dist_m out on the post axis beyond staging, driving straight at staging."""
    sx, sy, _ = POST4['staging']; nx, ny = POST4['outward']
    return Track('r', sx + nx * dist_m, sy + ny * dist_m, vx=-nx * speed, vy=-ny * speed, seen=0.)


def near_staging():
    sx, sy, syaw = POST4['staging']; nx, ny = POST4['outward']; px, py = -ny, nx
    return (sx + px * 2., sy + py * 2., syaw)       # 2 m to the side of staging


class LastPostRace(unittest.TestCase):
    def setUp(self):
        # Written for the 8 s incoming horizon (robot default 3 s since 12-11): keep testing that logic.
        patcher = mock.patch.object(trader, 'INCOMING_S', 8.)
        patcher.start()
        self.addCleanup(patcher.stop)
        debounce = mock.patch.object(trader, 'BUSY_CONFIRM_S', 0.)   # single-tick test: no 1 s debounce
        debounce.start()
        self.addCleanup(debounce.stop)

    def test_off_by_default(self):
        with mock.patch.dict(os.environ, {'TRADER_LAST_POST_RACE': ''}):
            self.assertFalse(TradingPost((0, 0), [POST4]).last_post_race)

    def test_we_win_against_a_slow_far_robot_only(self):
        c = TradingPost((0, 0), [POST4], last_post_race=True)
        o = lambda t: Observation(0., near_staging(), tracks=[t])   # noqa: E731
        self.assertTrue(c.we_win_the_race(o(incoming(6., .3)), POST4))      # 20 s away vs our ~2 s
        self.assertFalse(c.we_win_the_race(o(incoming(3., 1.)), POST4))     # 3 s away: inside the margin
        ox, oy = POST4['opening']
        self.assertFalse(c.we_win_the_race(o(Track('r', ox, oy, seen=0.)), POST4))   # already in the pocket

    def test_race_skips_the_wait_off_waits(self):
        for race, waiting in ((False, True), (True, False)):
            c = TradingPost((0, 0), [POST4], last_post_race=race)
            d = c.tick(Observation(0., near_staging(), tracks=[incoming(5., .5)]))   # 10 s to staging, in the lane within INCOMING_S
            self.assertEqual(d.state == 'WAIT_POST', waiting, (race, d))
            self.assertEqual(c.races, int(race))

    def test_occupied_last_post_keeps_waiting(self):
        sx, sy, syaw = POST4['staging']
        c = TradingPost((0, 0), [POST4], occupied_wait_s=0, last_post_race=True)
        d = c.tick(Observation(10., (sx, sy, syaw), occupied_posts={'post_4'}, tracks=[Track('r', sx + .45, sy, yaw=syaw)]))
        self.assertNotEqual(d.state, 'ATTEMPTED')
        self.assertEqual(c.order, ['post_4'])


if __name__ == '__main__':
    unittest.main()
