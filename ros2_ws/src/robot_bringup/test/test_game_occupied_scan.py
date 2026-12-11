"""occupied_posts from a simulated LiDAR scan through the car's own tracker (2026-12-10, laptop T1).

tracking.Tracker flags every track within 0.5*hypot(width, depth) + 0.3 m (0.754 m) of a post centre as known_post,
and GameCore.occupied skipped known_post tracks, so a robot docked in a pocket never made its post occupied on the car
(trader2d hands the Trader oracle tracks with known_post=False, so no bench saw it). game_core occupied_outward_m fixes
it (default off). Run: python test/test_game_occupied_scan.py (needs numpy).
"""
import json
import math
import random
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
sys.path.insert(0, str(HERE.parents[2] / 'robot_perception'))
from robot_bringup.game_core import GameCore  # noqa: E402
from robot_perception.post_fit import post_boxes, simulate_scan  # noqa: E402
from robot_perception.tracking import Tracker, cluster  # noqa: E402

POSTS = json.loads((HERE.parents[2] / 'robot_navigation' / 'config' / 'event_posts.json').read_text())
POST = POSTS[0]
ROBOT_L, ROBOT_W = .45, .30          # a rival car, nose against the pocket back wall
LIDAR_X = .1397


def staging_pose(post, dist=1.0, lateral=0.):
    nx, ny = post['outward']
    ox, oy = post['opening']
    return ox + nx * dist - ny * lateral, oy + ny * dist + nx * lateral, math.atan2(-ny, -nx)


def docked_robot(post, out_m=0.):
    """Robot box: nose at the pocket back wall (+ out_m further out), long axis along the pocket."""
    nx, ny = post['outward']
    ox, oy = post['opening']
    c = -post['pocket_depth_m'] + ROBOT_L / 2 + out_m
    return ox + nx * c, oy + ny * c, math.atan2(ny, nx), ROBOT_L, ROBOT_W


def tracks_for(car, boxes, scans=5, seed=0):
    rng = random.Random(seed)
    tr = Tracker(posts=POSTS)
    out = []
    x, y, yaw = car
    o = (x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw))
    for k in range(scans):
        ang, rngs = simulate_scan(car, boxes, rng)
        pts, rs = [], []
        for a, r in zip(ang, rngs):
            if math.isfinite(r):
                pts.append((o[0] + r * math.cos(yaw + a), o[1] + r * math.sin(yaw + a)))
                rs.append(r)
        inc = float(ang[1] - ang[0])
        out = tr.update(0.1 * k, cluster(pts, rs, inc))
    return out


def occupied(tracks, outward):
    g = GameCore(POSTS, occupied_outward_m=outward)
    return g.occupied(tracks)


class OccupiedFromScan(unittest.TestCase):
    def test_docked_robot_is_a_known_post_track_so_the_old_rule_never_sees_it(self):
        for dist, lat in ((1.0, 0.), (1.5, .2), (0.8, -.15)):
            tracks = tracks_for(staging_pose(POST, dist, lat), post_boxes(POST) + [docked_robot(POST)])
            near = [t for t in tracks if math.hypot(t['x'] - POST['opening'][0], t['y'] - POST['opening'][1]) <= .45]
            self.assertTrue(near, (dist, lat, tracks))
            self.assertTrue(all(t['known_post'] for t in near), near)
            self.assertEqual(occupied(tracks, None), [], (dist, lat))
            self.assertEqual(occupied(tracks, .10), [POST['id']], (dist, lat, tracks))

    def test_empty_post_is_never_occupied(self):
        for dist, lat in ((0.5, 0.), (1.0, 0.), (1.5, .3), (2.5, -.5), (1.0, .6)):
            for seed in range(3):
                tracks = tracks_for(staging_pose(POST, dist, lat), post_boxes(POST), seed=seed)
                self.assertEqual(occupied(tracks, .10), [], (dist, lat, seed, tracks))

    def test_old_rule_cannot_fire_anywhere(self):
        # every point within occupied_radius of the opening is inside the tracker's known_post circle
        g, tr = GameCore(POSTS), Tracker(posts=POSTS)
        for p in POSTS:
            ox, oy = p['opening'][:2]
            for k in range(72):
                for r in (0., .2, .45):
                    x, y = ox + r * math.cos(k * math.pi / 36), oy + r * math.sin(k * math.pi / 36)
                    self.assertTrue(tr.known_post(x, y), (p['id'], x, y))
        self.assertEqual(g.occupied_outward_m, None)

    def test_robot_half_out_of_the_pocket(self):
        tracks = tracks_for(staging_pose(POST, 1.4), post_boxes(POST) + [docked_robot(POST, out_m=.15)])
        self.assertEqual(occupied(tracks, None), [], tracks)
        self.assertEqual(occupied(tracks, .10), [POST['id']], tracks)


if __name__ == '__main__':
    unittest.main()
