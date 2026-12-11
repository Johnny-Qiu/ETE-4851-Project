"""Tile seam regressions with synthetic scenes and optional J21 course frames."""
import math
import os
from pathlib import Path
import unittest

import numpy as np

from test_lane import CONFIG, REPO_CONFIG, CameraModel, LaneDetector, render
from robot_perception.lane import cv2

FRAMES = Path(os.environ.get('J21_FRAMES', REPO_CONFIG.parent / 'race' / 'frames'))


@unittest.skipIf(cv2 is None, 'Tile seam detection requires OpenCV')
class TileSeamTests(unittest.TestCase):
    def make_frame(self, camera, offset=0., heading=0., tape=None, lane=True):
        source = render(camera, offset, heading, tape_at=tape, noise=0)
        dim = 155. + np.where(source == 30, -9. if lane else 0., 0.)
        dim += np.linspace(-18., 18., camera.w)
        full = CameraModel(camera.w, camera.h, camera.f, camera.horizon_row,
                           camera.cam_h, col_step=1, focal_x_px=camera.fx, yaw_deg=camera.yaw_deg)
        along = full.X * math.cos(heading) + full.Y * math.sin(heading)
        across = -full.X * math.sin(heading) + full.Y * math.cos(heading)
        ground = dim[full.v0:]
        for joint in (1.1, 2.624):
            ground[np.abs(along - joint) < 0.025] -= 9.
        if tape is not None:
            ground[(along >= tape) & (along < tape + 0.05) & (np.abs(across - offset) < 0.75)] = 25.
        dim += np.random.default_rng(11).normal(0, 2, source.shape)
        return np.clip(dim, 0, 255).astype(np.uint8)

    def test_front_and_rear_low_contrast_with_uneven_lighting(self):
        for name in ('front', 'rear'):
            camera = CameraModel.from_config(CONFIG, name)
            for offset, heading in ((0., 0.), (0.30, 0.), (-0.30, 0.12)):
                with self.subTest(camera=name, offset=offset, heading=heading):
                    image = self.make_frame(camera, offset, heading)
                    self.assertLess(LaneDetector(camera).detect(image)['confidence'], 0.5)
                    result = LaneDetector(camera, tile_seams=True).detect(image)
                    self.assertGreaterEqual(result['confidence'], 0.5)
                    self.assertAlmostEqual(result['lateral_offset_m'], offset, delta=0.04)
                    self.assertAlmostEqual(result['heading_err_rad'], heading, delta=math.radians(1.2))
                    self.assertTrue(1.47 <= result['lane_width_m'] <= 1.57)
                    self.assertIsNone(result['tape_distance_m'])

    def test_transverse_seams_are_neither_lane_boundaries_nor_tape(self):
        camera = CameraModel.from_config(CONFIG, 'front')
        image = self.make_frame(camera, lane=False)
        result = LaneDetector(camera, tile_seams=True).detect(image)
        self.assertLess(result['confidence'], 0.5)
        self.assertIsNone(result['tape_distance_m'])

    def test_thin_seams_report_vehicle_heading_for_yawed_camera(self):
        baseline = CameraModel.from_config(CONFIG, 'front')
        for yaw in (-17., 17.):
            with self.subTest(yaw=yaw):
                camera = CameraModel(baseline.w, baseline.h, baseline.f, baseline.horizon_row,
                                     baseline.cam_h, focal_x_px=baseline.fx, yaw_deg=yaw)
                image = self.make_frame(camera, tape=2.)
                detector = LaneDetector(camera, tile_seams=True)
                result = detector.detect(image)
                self.assertGreaterEqual(result['confidence'], 0.5)
                self.assertIn('image_lines', detector.last)
                self.assertAlmostEqual(result['heading_err_rad'], 0., delta=math.radians(1.2))
                self.assertAlmostEqual(result['lateral_offset_m'], 0., delta=.04)
                self.assertIsNotNone(result['tape_distance_m'])
                self.assertAlmostEqual(result['tape_distance_m'], 2., delta=.15)

    def test_clipped_ground_rejects_lane_and_clears_previous_overlay(self):
        camera = CameraModel.from_config(CONFIG, 'front')
        detector = LaneDetector(camera, tile_seams=True)
        image = self.make_frame(camera)
        self.assertGreaterEqual(detector.detect(image)['confidence'], .5)
        image[camera.v0:camera.v0 + 5] = 255
        result = detector.detect(image)
        self.assertEqual(result['confidence'], 0.)
        self.assertIsNone(result['tape_distance_m'])
        self.assertIsNone(detector.last)

    def test_dark_tape_still_detected_among_faint_seams(self):
        camera = CameraModel.from_config(CONFIG, 'front')
        image = self.make_frame(camera, offset=0.30, tape=3.)
        result = LaneDetector(camera, tile_seams=True).detect(image)
        self.assertGreaterEqual(result['confidence'], 0.5)
        self.assertAlmostEqual(result['lateral_offset_m'], 0.30, delta=0.06)
        self.assertIsNotNone(result['tape_distance_m'])
        self.assertAlmostEqual(result['tape_distance_m'], 3., delta=0.15)

    def test_j21_course_frames_at_a_common_exposure(self):
        expected = {'start_centre': 0., 'start_left03': 0.30, 'mid_ramp': 0., 'before_tape': None}
        course_tags = expected.keys() | {'bottom_rear'}
        directories = sorted(directory for directory in FRAMES.glob('*') if directory.is_dir())
        batches = []
        for batch in [*directories, FRAMES]:
            # Other sessions use the same exposure/gain filename format with different pose tags.
            frames = sorted(path for path in batch.glob('*_e*_g*.png')
                            if path.name.rsplit('_', 3)[0] in course_tags)
            if frames:
                batches.append((batch, frames))
        if not batches:
            if 'J21_FRAMES' in os.environ:
                self.fail(f'No J21 course-pose images at {FRAMES}')
            self.skipTest('J21 course frames have not been captured or supplied')
        front = CameraModel.from_config(CONFIG, 'front')
        rear = CameraModel.from_config(CONFIG, 'rear')
        for batch, frames in batches:
            with self.subTest(batch=batch.name):
                settings = []
                for path in sorted(batch.glob('start_centre_front_e*_g*.png')):
                    suffix = path.name.removeprefix('start_centre_front_')
                    results = {}
                    for tag, name, camera in [*((tag, 'front', front) for tag in expected),
                                              ('bottom_rear', 'rear', rear)]:
                        image_path = batch / f'{tag}_{name}_{suffix}'
                        if not image_path.exists():
                            continue
                        image = cv2.imread(str(image_path))
                        self.assertIsNotNone(image, image_path)
                        self.assertEqual(image.shape, (360, 640, 3))
                        results[tag] = LaneDetector(camera, tile_seams=True).detect(image)
                    settings.append((suffix, results))
                def passes(results):
                    if results.keys() != course_tags:
                        return False
                    for tag, result in results.items():
                        if result['confidence'] < 0.5 or not 1.47 <= result['lane_width_m'] <= 1.57:
                            return False
                        offset = expected.get(tag)
                        if offset is not None and abs(result['lateral_offset_m'] - offset) > 0.10:
                            return False
                    return all(result['tape_distance_m'] is None for result in results.values())
                self.assertTrue(any(passes(results) for _, results in settings), settings)
                # This dated batch has explicit operator labels: all settings
                # must work, rather than cherry-picking one successful sweep.
                # Future captures may include real tape and need their own labels.
                if batch.name != '20261202':
                    continue
                # Exposure-sweep labels apply to the original J21 filenames.
                # Later field/occlusion captures have separate labelled tests.
                for path in frames:
                    name = path.stem.rsplit('_', 3)[1]
                    detector = LaneDetector(front if name == 'front' else rear, tile_seams=True)
                    result = detector.detect(cv2.imread(str(path)))
                    with self.subTest(frame=path.name):
                        self.assertGreaterEqual(result['confidence'], 0.5)
                        self.assertTrue(1.47 <= result['lane_width_m'] <= 1.57)
                        self.assertIsNone(result['tape_distance_m'])
                        tag = path.name.rsplit(f'_{name}_', 1)[0]
                        if name == 'front' and expected.get(tag) is not None:
                            self.assertAlmostEqual(result['lateral_offset_m'], expected[tag], delta=0.10)


if __name__ == '__main__':
    unittest.main()
