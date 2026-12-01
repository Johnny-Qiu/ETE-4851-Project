"""Game adapter core (no ROS). Run: python test/test_game.py"""
import json
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
from robot_bringup.game_core import GameCore  # noqa: E402

POSTS_FILE = HERE.parents[2] / 'robot_navigation' / 'config' / 'event_posts.json'
POSTS = json.loads(POSTS_FILE.read_text())
TRACK = dict(id='t1', x=1.0, y=2.0, vx=0.5, vy=0.0, seen=105.0, yaw=0.0, length=0.4, width=0.25, moving_for=1.2,
             known_post=False, grey_block=False)


class Game(unittest.TestCase):
    def test_start_latches_and_seen_is_relative(self):
        g = GameCore(POSTS)
        g.set_tracks(dict(stamp=105.0, frame='map', tracks=[TRACK]))
        self.assertFalse(g.observation(105.1)['start'])
        g.start(100.0)
        g.start(103.0)  # second trigger does not move the start
        obs = g.observation(105.1)
        self.assertTrue(obs['start'])
        self.assertAlmostEqual(obs['tracks'][0]['seen'], 5.0)
        self.assertEqual(set(obs), {'start', 'tracks', 'occupied_posts', 'tags', 'blocked_for', 'hit_confirmed'})

    def test_event_code_accepts_the_observation(self):
        nav = HERE.parents[2] / 'robot_navigation'
        sys.path.insert(0, str(nav))
        try:
            from robot_navigation.events import Track
        except ImportError as exc:
            self.skipTest(f'event code not importable here: {exc}')
        g = GameCore(POSTS)
        g.start(100.0)
        g.set_tracks(dict(stamp=105.0, frame='map', tracks=[TRACK]))
        for t in g.observation(105.1)['tracks']:
            Track(**t)

    def test_wrong_frame_or_stale_tracks_are_dropped(self):
        g = GameCore(POSTS)
        g.set_tracks(dict(stamp=105.0, frame='odom', tracks=[TRACK]))
        self.assertEqual(g.observation(105.1)['tracks'], [])
        self.assertIn('map', g.warnings[0])
        g.set_tracks(dict(stamp=100.0, frame='map', tracks=[TRACK]))
        self.assertEqual(g.observation(105.1)['tracks'], [])

    def test_occupied_post(self):
        p = POSTS[0]
        ox, oy = p['opening'][:2]
        g = GameCore(POSTS)
        robot = dict(TRACK, x=ox + 0.1, y=oy, known_post=False)
        post_blob = dict(TRACK, id='t2', x=p['center'][0], y=p['center'][1], known_post=True)
        g.set_tracks(dict(stamp=105.0, frame='map', tracks=[robot, post_blob]))
        self.assertEqual(g.observation(105.1)['occupied_posts'], [p['id']])
        g.set_tracks(dict(stamp=105.0, frame='map', tracks=[post_blob]))
        self.assertEqual(g.observation(105.1)['occupied_posts'], [])

    def test_hit_and_reset(self):
        g = GameCore(POSTS)
        g.start(1.0)
        g.confirm_hit()
        self.assertTrue(g.observation(2.0)['hit_confirmed'])
        g.reset()
        o = g.observation(3.0)
        self.assertFalse(o['start'] or o['hit_confirmed'])


if __name__ == '__main__':
    unittest.main()
