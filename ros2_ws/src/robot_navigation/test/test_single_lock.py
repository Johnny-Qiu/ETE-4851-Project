"""One physical lock measurement drives both URDF and Nav2; fixtures never persist."""
import copy
import json
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from robot_description.geometry import lock_angle,turning_radius,UnmeasuredGeometry
from robot_description.description import generate
from robot_navigation.parameters import render

ROOT=Path(__file__).resolve().parents[4]

class SingleLock(unittest.TestCase):
    def setUp(self):
        self.geometry=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
        self.cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
        self.template=(ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text()
        from robot_description.geometry import load_mount
        self.mount=load_mount(ROOT/'johnny/config/lidar_mount.json')
    def test_unknown_gate_and_inspection_urdf(self):
        g=dict(self.geometry,steering_lock_angle_deg=None)
        with self.assertRaises(UnmeasuredGeometry):render(self.template,g,self.cad)
        xml=ET.fromstring(generate(g,self.mount,self.cad))
        for joint in xml.findall('joint'):
            if joint.attrib['name'].endswith('_steer'):
                self.assertEqual(float(joint.find('limit').attrib['upper']),0.)
    def test_one_edit_updates_both_radii_and_all_joint_limits(self):
        # Synthetic schema/calculation fixtures only, never robot measurements.
        before=copy.deepcopy(self.geometry)
        for angle in (20.,30.):
            g=dict(self.geometry,steering_lock_angle_deg=angle)
            radius=g['wheelbase_m']/(2*math.tan(math.radians(angle)))
            p=render(self.template,g,self.cad)
            self.assertAlmostEqual(p['controller_server']['ros__parameters']['FollowPath']['ackermann']['min_turning_r'],radius)
            self.assertAlmostEqual(p['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius'],radius)
            xml=ET.fromstring(generate(g,self.mount,self.cad))
            for joint in xml.findall('joint'):
                if joint.attrib['name'].endswith('_steer'):
                    limit=joint.find('limit')
                    self.assertAlmostEqual(float(limit.attrib['upper']),math.atan2(g['wheelbase_m']/2,radius-abs(self.cad['kinematics']['front_left']['pivot'][1])))
                    self.assertAlmostEqual(float(limit.attrib['lower']),-math.atan2(g['wheelbase_m']/2,radius-abs(self.cad['kinematics']['front_left']['pivot'][1])))
        self.assertEqual(self.geometry,before)
    def test_legacy_axle_fields_cannot_open_gate(self):
        g=dict(self.geometry,steering_lock_angle_deg=None,max_steer_angle_deg_front=35,max_steer_angle_deg_rear=35)
        with self.assertRaises(UnmeasuredGeometry):turning_radius(g)
    def test_invalid_values_fail(self):
        for value in (True,0,-1,90,float('nan'),float('inf'),'30'):
            with self.subTest(value=value),self.assertRaises(ValueError):
                lock_angle(dict(self.geometry,steering_lock_angle_deg=value))
    def test_json_fingerprint_survives_linux_checkout(self):
        import tempfile
        from robot_description.geometry import sha256
        folder=ROOT/'ros2_ws/log'
        folder.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory(dir=folder) as temp:
            first=Path(temp)/'lf.json';second=Path(temp)/'crlf.json'
            first.write_bytes(b'{"steering_lock_angle_deg":null}\n')
            second.write_bytes(b'{\r\n  "steering_lock_angle_deg": null\r\n}\r\n')
            self.assertEqual(sha256(first),sha256(second))
            second.write_text('{"steering_lock_angle_deg":30}')
            self.assertNotEqual(sha256(first),sha256(second))
    def test_single_source_schema(self):
        self.assertIn('steering_lock_angle_deg',self.geometry)
        self.assertNotIn('max_steer_angle_deg_front',self.geometry)
        self.assertNotIn('max_steer_angle_deg_rear',self.geometry)

if __name__=='__main__':unittest.main()