import json
import math
from pathlib import Path
import tempfile
import unittest

from robot_description.camera_geometry import load_cameras, simulator_camera_matrix, optical_rpy, calibrate_simulator_image
from robot_description.frames import rotation
from robot_navigation.race_braking import tape_braking_decision, brake_trigger_distance_m

ROOT = Path(__file__).resolve().parents[4]
# J19 geometry the projection checks were written for (pre-J33 mount); the live J33 file is johnny/config.
GEOMETRY = ROOT / 'ros2_ws/src/robot_perception/test/data/j19_config/camera_geometry.json'
ROBOT = ROOT / 'johnny/config/robot_geometry.json'
MOUNTS = ROOT / 'simulation/coppeliasim/config/camera_mounts.json'


class CameraGeometryTests(unittest.TestCase):
    def test_shared_projection_uses_j19_height_and_vertical_intrinsics(self):
        cameras = load_cameras(GEOMETRY, MOUNTS, ROBOT)
        for name, horizon, tilt_deg in [('front', 85, 10.7), ('rear', 114, 7.5)]:
            with self.subTest(camera=name):
                cam = cameras[name]
                self.assertEqual(cam['xyz'][1:], [0., .205])
                self.assertEqual(cam['resolution'], [640, 360])
                self.assertEqual(cam['focal_length_px'], 499)
                self.assertEqual(cam['focal_x_px'], 440)
                self.assertAlmostEqual(cam['horizontal_fov_rad'], 2*math.atan(320/440))
                self.assertAlmostEqual(cam['vertical_fov_rad'], 2*math.atan(180/499))
                self.assertEqual(cam['horizon_row_px'], horizon)
                self.assertAlmostEqual(cam['down_pitch_rad'], math.atan2(180 - horizon, 499))
                self.assertAlmostEqual(math.degrees(cam['down_pitch_rad']), tilt_deg, delta=.1)
        self.assertEqual(cameras['front']['xyz'][0], .17)

    def test_native_square_pixel_image_resamples_to_measured_horizontal_and_vertical_projection(self):
        from PIL import Image, ImageDraw
        cam = load_cameras(GEOMETRY, MOUNTS, ROBOT)['front']
        image = Image.new('RGB', (640, 360)); draw = ImageDraw.Draw(image)
        # Independent ray (x/z=.2, y/z=.2), square-pixel native f=440.
        draw.ellipse((406, 266, 410, 270), fill='white')
        output = calibrate_simulator_image(image, cam)
        points = [(x, y) for y in range(270, 290) for x in range(400, 420)
                  if output.getpixel((x, y))[0] > 100]
        self.assertTrue(points)
        self.assertAlmostEqual(sum(x for x,y in points)/len(points), 320+440*.2, delta=1.)
        self.assertAlmostEqual(sum(y for x,y in points)/len(points), 180+499*.2, delta=1.)
        self.assertEqual(output.size, (640, 360))

    def test_optical_frame_and_rendering_pose_agree(self):
        for cam in load_cameras(GEOMETRY, MOUNTS, ROBOT).values():
            m = simulator_camera_matrix(cam)
            r = rotation(optical_rpy(cam))
            for i in range(3):
                for j, sign in enumerate([-1, -1, 1]):
                    self.assertAlmostEqual(r[i][j], sign*m[4*i+j])
            self.assertLess(m[10], 0.)  # both cameras look down

    def test_confirmed_rear_gap_comes_from_shared_tire_geometry(self):
        cam = load_cameras(GEOMETRY, MOUNTS, ROBOT)['rear']
        self.assertTrue(cam['braking_geometry_ready'])
        self.assertAlmostEqual(cam['tire_edge_x_m'], -.1665)
        self.assertAlmostEqual(cam['lens_to_edge_m'], .0565)
        self.assertIsNone(cam['reported_lens_to_edge_m'])

    def test_square_pixel_projection_follows_changed_focal_and_horizon(self):
        g = json.loads(GEOMETRY.read_text())
        g.pop('focal_x_px', None)
        g['focal_length_px'] = 900
        g['front']['horizon_row_px'] = 130
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/'camera.json';p.write_text(json.dumps(g))
            cam = load_cameras(p, MOUNTS, ROOT / 'johnny/config/robot_geometry.json')['front']
        self.assertAlmostEqual(cam['down_pitch_rad'], math.atan2(50, 900))
        self.assertAlmostEqual(cam['horizontal_fov_rad'], 2*math.atan(320/900))

    def test_front_lens_at_tire_edge_has_no_offset(self):
        cam = load_cameras(GEOMETRY, MOUNTS, ROBOT)['front']
        self.assertEqual(tape_braking_decision(.3, .2, cam)['edge_to_tape_m'], .3)
        self.assertFalse(tape_braking_decision(.3, .2, cam)['should_brake'])
        self.assertTrue(tape_braking_decision(.2, .2, cam)['should_brake'])

    def test_recessed_rear_lens_brakes_earlier_with_correct_sign(self):
        # Independent example: edge 22 cm rearward of lens. Tape only 8 cm
        # beyond that edge must trigger a 20 cm stop, in reverse as in forward.
        d = tape_braking_decision(.3, .2, {'lens_to_edge_m': .22})
        self.assertTrue(d['should_brake'])
        self.assertAlmostEqual(d['edge_to_tape_m'], .08)
        self.assertAlmostEqual(d['lens_brake_trigger_m'], .42)

    def test_unknown_nonfinite_or_negative_offsets_are_rejected(self):
        for bad in [None, float('nan'), float('inf'), -.01, True]:
            with self.assertRaises(ValueError):brake_trigger_distance_m(.2, bad)
        self.assertTrue(tape_braking_decision(-.1, .2, {'lens_to_edge_m': 0.})['should_brake'])


if __name__ == '__main__':unittest.main()
