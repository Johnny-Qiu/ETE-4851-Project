"""Offline lane detector tests on synthetic frames rendered with the same camera model (no ROS).
Run: python test/test_lane.py"""
import math
import sys
import time
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_perception.lane import LANE_WIDTH_M, CameraModel, LaneDetector  # noqa: E402

REPO_CONFIG = Path(__file__).resolve().parents[4] / 'johnny' / 'config'
# The recorded J19/J21 frames come from the old mount (0.205 m, upside down): replay them with the
# J19 geometry they were taken with. The car's live geometry (J33 refit, 2026-12-10) is in REPO_CONFIG.
CONFIG = Path(__file__).resolve().parent / 'data' / 'j19_config'


def render(cam, offset_left=0.0, heading_left=0.0, tape_at=None, line_w=0.05, lane_w=LANE_WIDTH_M,
           only=None, noise=8, seed=1, render_cam=None):
    """Concrete-grey frame: lane lines (and optional tape) seen by `render_cam` (default cam).
    offset_left + = car left of the lane centre; heading_left + = car pointing left of the lane."""
    rc = render_cam or cam
    rc = CameraModel(rc.w, rc.h, rc.f, rc.horizon_row, rc.cam_h, col_step=1,
                     focal_x_px=rc.fx, yaw_deg=rc.yaw_deg)  # full-res renderer
    rng = np.random.default_rng(seed)
    img = np.full((rc.h, rc.w), 150, np.float64)
    img[:rc.v0, :] = 200  # sky / background above the ground region
    X, Y = rc.X, rc.Y
    psi = heading_left
    yp = -X * math.sin(psi) + Y * math.cos(psi)
    xp = X * math.cos(psi) + Y * math.sin(psi)
    centre = offset_left
    ground = np.full(X.shape, 150.0)
    if only != 'right':
        ground[np.abs(yp - (centre - lane_w / 2)) < line_w / 2] = 30
    if only != 'left':
        ground[np.abs(yp - (centre + lane_w / 2)) < line_w / 2] = 30
    if tape_at is not None:
        ground[(xp > tape_at) & (xp < tape_at + 0.05) & (np.abs(yp - centre) < lane_w / 2)] = 30
    ground[~np.isfinite(X)] = 200
    img[rc.v0:, :] = ground
    img += rng.normal(0, noise, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


class LaneTests(unittest.TestCase):
    def setUp(self):
        self.cam = CameraModel.from_config(CONFIG, 'front')

    def run_frames(self, det, img, n=8):
        for _ in range(n):  # width scale converges over a few frames
            r = det.detect(img)
        return r

    def test_centred(self):
        r = self.run_frames(LaneDetector(self.cam), render(self.cam))
        self.assertGreater(r['confidence'], 0.9)
        self.assertAlmostEqual(r['lateral_offset_m'], 0.0, delta=0.03)
        self.assertAlmostEqual(r['heading_err_rad'], 0.0, delta=math.radians(1))
        self.assertAlmostEqual(r['lane_width_m'], LANE_WIDTH_M, delta=0.05)
        self.assertIsNone(r['tape_distance_m'])

    def test_offset_and_heading_signs(self):
        for off, hd in ((0.3, 0.0), (-0.3, 0.0), (0.0, 0.15), (0.0, -0.15), (0.25, -0.1), (-0.4, 0.2)):
            with self.subTest(off=off, hd=hd):
                r = self.run_frames(LaneDetector(self.cam), render(self.cam, off, hd))
                self.assertGreaterEqual(r['confidence'], 0.5)
                self.assertAlmostEqual(r['lateral_offset_m'], off, delta=0.04)
                self.assertAlmostEqual(r['heading_err_rad'], hd, delta=math.radians(1.2))

    def test_single_line_uses_known_width(self):
        for side in ('left', 'right'):
            with self.subTest(side=side):
                r = self.run_frames(LaneDetector(self.cam), render(self.cam, 0.2, 0.05, only=side))
                self.assertAlmostEqual(r['confidence'], 0.55)
                self.assertAlmostEqual(r['lateral_offset_m'], 0.2, delta=0.05)

    def test_tape_distance(self):
        for d in (0.6, 1.0, 2.0, 3.0):
            with self.subTest(d=d):
                r = self.run_frames(LaneDetector(self.cam), render(self.cam, 0.1, 0.05, tape_at=d))
                self.assertIsNotNone(r['tape_distance_m'])
                self.assertAlmostEqual(r['tape_distance_m'], d, delta=0.05 + 0.03 * d)
                self.assertAlmostEqual(r['lateral_offset_m'], 0.1, delta=0.05)

    def test_wrong_focal(self):
        """Real focal unknown until J19 (360-900 px). Lateral offset does not depend on it (du/dv = X cos(pitch)/h);
        forward distances (tape) and heading DO scale with it: the J19 tape test sets the brake point."""
        for f, tape_lo, tape_hi in ((360, 1.6, 2.2), (700, 0.8, 1.2), (900, 0.6, 0.95)):  # config fy 499
            with self.subTest(f=f):
                true_cam = CameraModel.from_config(CONFIG, "front", focal_px=f, focal_x_px=f * 440 / 499)
                img = render(self.cam, 0.3, 0.05, tape_at=1.5, render_cam=true_cam)
                r = self.run_frames(LaneDetector(self.cam), img, n=20)
                self.assertGreaterEqual(r['confidence'], 0.5)
                self.assertAlmostEqual(r['lateral_offset_m'], 0.3, delta=0.03)
                self.assertTrue(tape_lo < r['tape_distance_m'] < tape_hi, r['tape_distance_m'])

    def test_no_lane(self):
        img = np.random.default_rng(0).normal(150, 8, (360, 640)).clip(0, 255).astype(np.uint8)
        r = LaneDetector(self.cam).detect(img)
        self.assertLess(r['confidence'], 0.5)

    def test_rear_camera(self):
        cam = CameraModel.from_config(CONFIG, 'rear')
        r = self.run_frames(LaneDetector(cam), render(cam, -0.2, 0.1))
        self.assertAlmostEqual(r['lateral_offset_m'], -0.2, delta=0.04)
        self.assertAlmostEqual(r['heading_err_rad'], 0.1, delta=math.radians(1.2))

    def test_speed(self):
        det = LaneDetector(self.cam)
        img = render(self.cam, 0.1, 0.05, tape_at=2.0)
        det.detect(img)
        t = time.perf_counter()
        for _ in range(20):
            det.detect(img)
        ms = (time.perf_counter() - t) / 20 * 1000
        print(f'\n  detect: {ms:.1f} ms/frame on this machine')
        self.assertLess(ms, 60)


if __name__ == '__main__':
    unittest.main(verbosity=2)
