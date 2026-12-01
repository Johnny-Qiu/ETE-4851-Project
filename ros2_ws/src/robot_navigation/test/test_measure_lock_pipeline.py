"""Offline CLI integration: copied geometry -> measured lock -> Nav2 YAML + URDF.

Targets the project's Nav2 1.5.2 parameter template; never launches ROS or uses
hardware. All --write calls and generated outputs are confined to a temp folder.
"""
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[4]
GEOMETRY = ROOT / 'johnny/config/robot_geometry.json'
TEMPLATE = ROOT / 'ros2_ws/src/robot_navigation/config/nav2_initial.yaml'
CAD = ROOT / 'ros2_ws/src/robot_description/meshes/cad_manifest.json'
MOUNT = ROOT / 'johnny/config/lidar_mount.json'


class MeasuredLockPipeline(unittest.TestCase):
    def setUp(self):
        self.real_bytes = GEOMETRY.read_bytes()
        folder = ROOT / 'ros2_ws/log'
        folder.mkdir(parents=True, exist_ok=True)
        self.temp = tempfile.TemporaryDirectory(prefix='lock-pipeline-', dir=folder)
        self.addCleanup(self.temp.cleanup)
        self.folder = Path(self.temp.name)
        self.env = dict(os.environ)
        packages = [ROOT / 'ros2_ws/src/robot_navigation',
                    ROOT / 'ros2_ws/src/robot_description']
        self.env['PYTHONPATH'] = os.pathsep.join(
            [str(p) for p in packages] + [self.env.get('PYTHONPATH', '')])

    def tearDown(self):
        self.assertEqual(GEOMETRY.read_bytes(), self.real_bytes,
                         'The real robot geometry must remain byte-for-byte unchanged')

    def copy_geometry(self, name):
        directory = self.folder / name
        directory.mkdir()
        copy = directory / 'robot_geometry.json'
        shutil.copy2(GEOMETRY, copy)
        self.assertNotEqual(copy.resolve(), GEOMETRY.resolve())
        # Ensure this test still checks the closed gate after real calibration.
        data = json.loads(copy.read_text(encoding='utf-8-sig'))
        data['steering_lock_angle_deg'] = None
        copy.write_text(json.dumps(data), encoding='utf-8')
        return copy, data

    def run_cli(self, *args):
        return subprocess.run([sys.executable, *map(str, args)], env=self.env,
                              capture_output=True, text=True, timeout=15, cwd=ROOT)

    def render_parameters(self, geometry):
        output = geometry.parent / 'nav2.yaml'
        result = self.run_cli('-m', 'robot_navigation.parameters',
                              '--geometry', geometry, '--template', TEMPLATE,
                              '--cad-manifest', CAD, '--output', output)
        return result, output

    def test_write_then_render_in_both_modes(self):
        for mode in ('front-only', 'opposite-phase'):
            with self.subTest(mode=mode):
                copy, original = self.copy_geometry(mode)
                closed, output = self.render_parameters(copy)
                self.assertNotEqual(closed.returncode, 0)
                self.assertIn('UNMEASURED_LOCK_ANGLE', closed.stderr)
                self.assertFalse(output.exists())

                diameter = 1.2  # Synthetic outer-front-wheel track diameter, metres.
                written = self.run_cli(ROOT / 'scripts/measure_lock_angle.py',
                                       diameter, '--mode', mode,
                                       '--geometry', copy, '--write')
                self.assertEqual(written.returncode, 0, written.stderr)
                measured = json.loads(copy.read_text())
                angle = measured['steering_lock_angle_deg']
                self.assertGreater(angle, 0)
                self.assertLess(angle, 90)
                self.assertEqual(dict(measured, steering_lock_angle_deg=None), original)

                opened, output = self.render_parameters(copy)
                self.assertEqual(opened.returncode, 0, opened.stderr)
                parsed = yaml.safe_load(output.read_text())  # Actual rendered file.
                radius = measured['wheelbase_m'] / (2 * math.tan(math.radians(angle)))
                self.assertAlmostEqual(parsed['controller_server']['ros__parameters']
                    ['FollowPath']['ackermann']['min_turning_r'], radius)
                self.assertAlmostEqual(parsed['planner_server']['ros__parameters']
                    ['GridBased']['minimum_turning_radius'], radius)
                self.assertNotIn('UNMEASURED_LOCK_RADIUS_M', output.read_text())
                arm = measured['wheelbase_m'] / (1 if mode == 'front-only' else 2)
                reference_radius = radius * (2 if mode == 'front-only' else 1)
                self.assertAlmostEqual(2 * math.hypot(
                    arm, reference_radius + measured['track_width_m'] / 2), diameter)

                urdf = copy.parent / 'agv.urdf'
                described = self.run_cli('-m', 'robot_description.description',
                    '--geometry', copy, '--lidar-mount', MOUNT,
                    '--cad-manifest', CAD, '--output', urdf)
                self.assertEqual(described.returncode, 0, described.stderr)
                steering = [j for j in ET.parse(urdf).getroot().findall('joint')
                            if j.attrib['name'].endswith('_steer')]
                self.assertEqual(len(steering), 4)
                for joint in steering:
                    self.assertAlmostEqual(float(joint.find('limit').attrib['upper']),
                                           math.atan2(measured['wheelbase_m']/2,radius-abs(json.loads(CAD.read_text())['kinematics']['front_left']['pivot'][1])))
                    self.assertAlmostEqual(float(joint.find('limit').attrib['lower']),
                                           -math.atan2(measured['wheelbase_m']/2,radius-abs(json.loads(CAD.read_text())['kinematics']['front_left']['pivot'][1])))

    def test_impossible_diameter_rejected_without_writing(self):
        for mode in ('front-only', 'opposite-phase'):
            with self.subTest(mode=mode):
                copy, data = self.copy_geometry(mode)
                before = copy.read_bytes()
                result = self.run_cli(ROOT / 'scripts/measure_lock_angle.py',
                    data['track_width_m'] / 2, '--mode', mode,
                    '--geometry', copy, '--write')
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('diameter is too small', result.stderr)
                self.assertEqual(copy.read_bytes(), before)
                rejected, output = self.render_parameters(copy)
                self.assertNotEqual(rejected.returncode, 0)
                self.assertFalse(output.exists())

    def test_lock_at_or_above_90_rejected(self):
        for angle in (90, 95):
            with self.subTest(angle=angle):
                copy, data = self.copy_geometry(str(angle))
                data['steering_lock_angle_deg'] = angle
                copy.write_text(json.dumps(data))
                before = copy.read_bytes()
                rejected, output = self.render_parameters(copy)
                self.assertNotEqual(rejected.returncode, 0)
                self.assertIn('steering_lock_angle_deg', rejected.stderr)
                self.assertFalse(output.exists())
                self.assertEqual(copy.read_bytes(), before)


if __name__ == '__main__':
    unittest.main()