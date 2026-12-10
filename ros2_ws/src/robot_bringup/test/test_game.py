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
        self.assertEqual(set(obs), {'start', 'tracks', 'occupied_posts', 'tags', 'blocked_for', 'hit_confirmed',
                                    'referee_start_s'})

    def test_referee_start_s_is_the_seen_origin(self):
        g = GameCore(POSTS)
        self.assertNotIn('referee_start_s', g.observation(99.0))   # optional: absent until the start
        g.set_tracks(dict(stamp=105.0, frame='map', tracks=[TRACK]))
        g.start(100.0)
        g.start(103.0)
        obs = g.observation(105.1)
        self.assertEqual(obs['referee_start_s'], 100.0)
        self.assertAlmostEqual(obs['tracks'][0]['seen'], TRACK['seen'] - obs['referee_start_s'])
        json.dumps(obs, allow_nan=False)
        g.reset()
        self.assertNotIn('referee_start_s', g.observation(106.0))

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

    def test_blocked_for_from_safety_stop(self):
        g = GameCore(POSTS)
        self.assertEqual(g.observation(10.0)['blocked_for'], 0.0)            # no drive status yet
        g.set_drive_status(10.0, dict(safety_stop=False, reason='Safety limit 0.00 m/s'))   # sticky reason: ignored
        self.assertEqual(g.blocked_for(10.0), 0.0)
        for t in (10.5, 11.0, 13.0, 15.5, 16.0):
            g.set_drive_status(t, dict(safety_stop=True))
        self.assertAlmostEqual(g.observation(16.2)['blocked_for'], 5.7)      # since 10.5
        self.assertEqual(g.blocked_for(17.6), 0.0)                           # status stale (> 1.5 s): unknown
        g.set_drive_status(16.5, dict(safety_stop=False))                    # cleared: starts over
        g.set_drive_status(17.0, dict(safety_stop=True))
        self.assertAlmostEqual(g.blocked_for(17.5), 0.5)
        g.reset()
        self.assertEqual(g.blocked_for(17.5), 0.0)

    def test_blocked_for_from_follower_no_progress(self):
        g = GameCore(POSTS)
        g.set_follower_status(20.0, dict(state='ABORTED: no progress for 10 s'))
        self.assertEqual(g.blocked_for(20.5), 10.0)
        self.assertEqual(g.blocked_for(22.0), 0.0)                           # one pulse, the re-sent goal starts over
        g.set_follower_status(30.0, dict(state='ABORTED: goal behind'))      # other aborts do not count
        g.set_follower_status(30.0, dict(state='DRIVING'))
        self.assertEqual(g.blocked_for(30.1), 0.0)

    def test_trader_reorders_on_blocked_for(self):
        nav = HERE.parents[2] / 'robot_navigation'
        sys.path.insert(0, str(nav))
        try:
            from robot_navigation.event_common import Observation
            from robot_navigation.trader import TradingPost
        except ImportError as exc:
            self.skipTest(f'event code not importable here: {exc}')
        g = GameCore(POSTS)
        for t in range(0, 7):
            g.set_drive_status(100.0 + t, dict(safety_stop=True))
        tp = TradingPost((0, 0), POSTS, .25, .22)
        first = tp.order[0] if getattr(tp, 'order', None) else None
        if first is None:
            self.skipTest('Trader has no order before the first tick')
        o = Observation(now=6.0, pose=(0., 0., 0.), blocked_for=g.blocked_for(106.0))
        self.assertGreater(o.blocked_for, 5)
        d = tp.tick(o)
        self.assertEqual(d.state, 'REORDER')
        self.assertNotEqual(tp.order[0], first)

    def test_hit_and_reset(self):
        g = GameCore(POSTS)
        g.start(1.0)
        g.confirm_hit()
        self.assertTrue(g.observation(2.0)['hit_confirmed'])
        g.reset()
        o = g.observation(3.0)
        self.assertFalse(o['start'] or o['hit_confirmed'])


class PostTags(unittest.TestCase):
    """Event 4: tags from the LiDAR U-post fit (robot_perception.post_fit) instead of {}."""

    def setUp(self):
        sys.path.insert(0, str(HERE.parents[2] / 'robot_perception'))

    def test_no_localizer_no_tags(self):
        g = GameCore(POSTS)
        g.start(100.)
        self.assertEqual(g.observation(101.)['tags'], {})

    def test_scan_near_a_post_gives_its_tag_with_seen_since_the_start(self):
        import math
        import random
        from robot_perception.post_fit import (PostLocalizer, compose, invert, post_boxes, scan_to_rays,
                                               simulate_scan)
        post = POSTS[0]
        nx, ny = post['outward']
        car = (post['opening'][0] + nx, post['opening'][1] + ny, post['yaw'])     # 1 m out, facing the pocket
        start = compose(car, (-2., 0., 0.))                                       # start pose 2 m behind
        odom = compose(invert(start), car)                                        # odometry after driving 2 m
        g = GameCore(POSTS, localizer=PostLocalizer(POSTS, start_correction=start))
        g.start(100.)
        # the real C1 is mounted upside down (roll pi): the scan's angles run the other way round
        ang, rng = simulate_scan(car, [b for p in POSTS for b in post_boxes(p)], random.Random(5))
        flipped = rng[::-1]
        a, r, lidar = scan_to_rays(-ang[-1], ang[1] - ang[0], flipped, .05, 12., (.1397, 0., .16), (1., 0., 0., 0.))
        for i in range(3):
            g.set_scan(110. + .1 * i, odom, a, r, lidar)
        g.set_odom(110.25, odom)
        tag = g.observation(110.25)['tags'][post['id']]
        self.assertAlmostEqual(tag['seen'], 10.2, places=3)
        self.assertTrue(tag['lidar_clear'])
        self.assertAlmostEqual(tag['back_wall_distance_m'], 1. + post['pocket_depth_m'] - .17, delta=.03)
        self.assertAlmostEqual(tag['lateral_m'], 0., delta=.03)
        self.assertAlmostEqual(tag['yaw_error_rad'], 0., delta=math.radians(1.5))

    def test_scan_to_rays_upside_down_mount_and_self_hits(self):
        import math
        from robot_perception.post_fit import scan_to_rays
        # one return straight ahead and one at +30 deg in the laser frame; roll pi mirrors +30 -> -30 in base_link
        a, r, lidar = scan_to_rays(0., math.radians(30), [2., 2.], .05, 12., (.1, 0., .16), (1., 0., 0., 0.))
        self.assertAlmostEqual(a[0], 0.)
        self.assertAlmostEqual(a[1], -math.radians(30))
        self.assertEqual(lidar, (.1, 0.))
        a, r, _ = scan_to_rays(0., .1, [.05, float('inf'), float('nan'), .01], .02, 12., (.1, 0., .16), (0., 0., 0., 1.))
        self.assertTrue(math.isnan(r[0]))       # 0.05 m ahead of the LiDAR = inside the car's own outline
        self.assertTrue(math.isinf(r[1]))
        self.assertTrue(math.isnan(r[2]) and math.isnan(r[3]))



class CameraGateInObservation(unittest.TestCase):
    """camera_gate (2026-12-09): camera tracks reach the event code only from behind a known block; seen relative."""
    def test_occluded_detection_becomes_a_track_and_open_one_does_not(self):
        import math
        sys.path.insert(0, str(HERE.parents[2] / 'robot_perception'))
        from robot_perception.camera_gate import CameraGate
        core = GameCore([])
        core.camera_gate = CameraGate([(4.0, 0.0, math.pi / 2, 0.4064, 0.2032)])
        core.pose = (0., 0., 0.)
        core.start(100.)

        def det(target, t):
            b = math.atan2(target[1], target[0] - .2)
            return dict(t=t, bearing=b, range_m=math.hypot(target[0] - .2, target[1]), sigma_r=.4, sigma_b=.01,
                        lens_x=.2, cam_yaw=0.)
        core.set_tracks(dict(stamp=99.5, frame='map', tracks=[]))
        core.add_camera([det((4.3, 2.5), 99.5)])                         # in the open, inside LiDAR range: dropped
        self.assertEqual(core.observation(99.5)['tracks'], [])
        for t in (100.2, 100.4):
            core.set_tracks(dict(stamp=t, frame='map', tracks=[]))
            core.add_camera([det((4.5, 0.05), t)])                       # behind the block
            obs = core.observation(t)
        ids = [tr['id'] for tr in obs['tracks']]
        self.assertEqual(ids, ['cam_occluded'])
        self.assertAlmostEqual(obs['tracks'][0]['seen'], 0.4, places=3)
        self.assertEqual(core.camera_gate.counts['open_dropped'], 1)
        core.camera_gate = None                                          # off: detections ignored
        core.add_camera([det((4.5, 0.05), 100.6)])
        core.set_tracks(dict(stamp=100.6, frame='map', tracks=[]))
        self.assertEqual(core.observation(100.6)['tracks'], [])


class RearGuardInput(unittest.TestCase):
    """Rear guard (2026-12-10): rear-camera robot ranges reach the Trader only while fresh; JSON never carries Infinity."""

    def test_fresh_nearest_range_clear_and_stale(self):
        g = GameCore(POSTS)
        self.assertNotIn('rear_robot_m', g.observation(1.0))                       # never seen: no key (today's car)
        g.set_rear(1.0, [dict(range_m=1.4), dict(range_m=0.45), dict(range_m=None)])
        self.assertEqual(g.observation(1.2)['rear_robot_m'], 0.45)
        g.set_rear(2.0, [])
        self.assertEqual(g.observation(2.1)['rear_robot_m'], GameCore.REAR_CLEAR_M)
        self.assertNotIn('rear_robot_m', g.observation(2.0 + g.rear_max_age + .01))  # stale = no data
        json.dumps(g.observation(2.1), allow_nan=False)


if __name__ == '__main__':
    unittest.main()
