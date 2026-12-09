"""Offline tests for post_fit_check.py (no ROS): synthetic C1 scans of a U-post through the real mount maths.

    python -m pytest johnny/diagnostics/test_post_fit_check.py
"""
import json
import math
import random
import tempfile
import unittest
from pathlib import Path

import numpy as np

import post_fit_check as pc
from robot_perception.post_fit import post_boxes, simulate_scan

POST = json.loads(pc.POSTS_FILE.read_text())[0]
MOUNT = dict(frame='laser', x=.1397, y=0., z=.1626, roll=math.pi, yaw=0.)   # lidar_mount.json today


def raw_scans(ahead, left=0., yaw_deg=0., n=5, mount=MOUNT, seed=1):
    """Scans as the upside-down C1 publishes them (laser frame, mirrored) of POST placed at (ahead, left, yaw) in the
    car frame, car at the map origin."""
    pp = (POST['opening'][0], POST['opening'][1], POST['yaw'])
    # car pose in the map such that the post sits at (ahead, left, yaw) in the car frame: car = post o inv(rel)
    from robot_perception.post_fit import compose, invert
    car = compose(pp, invert((ahead, left, math.radians(yaw_deg))))
    xyz, q = pc.mount_from_json(mount)
    rng = random.Random(seed)
    out = []
    for _ in range(n):
        a, r = simulate_scan(car, post_boxes(POST), rng=rng, lidar_x=mount['x'])
        if mount['roll']:
            r = r[::-1]          # upside down: raw angle +t looks at car angle -t
        out.append(dict(angle_min=float(a[0]), angle_increment=float(a[1] - a[0]), range_min=.05, range_max=12.,
                        ranges=[float(v) if np.isfinite(v) else None for v in r], mount_xyz=list(xyz), mount_q=list(q)))
    return out


class PostFitCheck(unittest.TestCase):
    def test_quaternion_upside_down(self):
        _, q = pc.mount_from_json(MOUNT)
        self.assertEqual(tuple(round(v, 6) for v in q), (1., 0., 0., 0.))
        _, q = pc.mount_from_json(dict(MOUNT, roll=0., yaw=math.pi / 2))
        self.assertAlmostEqual(q[2], math.sin(math.pi / 4))

    def test_pass_at_taped_pose(self):
        for ahead, left, yaw in ((2., 0., 0.), (1.5, .3, 10.), (2.5, -.2, -8.)):
            ok, lines = pc.verdict(pc.fit_scans(raw_scans(ahead, left, yaw), POST, (ahead, left, math.radians(yaw))),
                                   (ahead, left, math.radians(yaw)))
            self.assertTrue(ok, '\n'.join(lines))

    def test_fail_when_tape_is_off(self):
        scans = raw_scans(2.15, 0.)          # post really 0.15 m further than the tape says
        ok, lines = pc.verdict(pc.fit_scans(scans, POST, (2., 0., 0.)), (2., 0., 0.))
        self.assertFalse(ok, '\n'.join(lines))

    def test_fail_when_mount_mirrored(self):
        scans = raw_scans(2., .3, 0., mount=dict(MOUNT, roll=0.))   # published upright, json says upside down
        for s in scans:
            s['mount_q'] = [1., 0., 0., 0.]
        ok, lines = pc.verdict(pc.fit_scans(scans, POST, (2., .3, 0.)), (2., .3, 0.))
        self.assertFalse(ok, '\n'.join(lines))

    def test_replay_main(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / 'scans.json'
            f.write_text(json.dumps(raw_scans(2., 0.)))
            self.assertEqual(pc.main(['--ahead', '2.0', '--scans', str(f)]), 0)
            self.assertEqual(pc.main(['--ahead', '2.3', '--scans', str(f)]), 1)


if __name__ == '__main__':
    unittest.main()
