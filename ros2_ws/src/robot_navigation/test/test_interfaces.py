"""Offline INTERFACES.md regression checks; no ROS or simulator access."""
import json
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from robot_navigation.bridge_math import command_is_fresh,referee_state,world_to_body
from robot_description.description import generate
from robot_description.frames import rotation
from robot_description.geometry import load_mount

ROOT=Path(__file__).resolve().parents[4]

class InterfaceContract(unittest.TestCase):
    def test_truth_twist_uses_tilted_body_axes_on_the_race_grade(self):
        angle=math.radians(5.);q=(0.,-math.sin(angle/2),0.,math.cos(angle/2))
        linear=world_to_body(q,(math.cos(angle),0.,math.sin(angle)))
        angular=world_to_body(q,(-math.sin(angle),0.,math.cos(angle)))
        for measured,expected in zip(linear,(1.,0.,0.)):self.assertAlmostEqual(measured,expected)
        for measured,expected in zip(angular,(0.,0.,1.)):self.assertAlmostEqual(measured,expected)

    def test_scripted_opponent_needs_explicit_fresh_referee_authority(self):
        self.assertTrue(referee_state((10.,dict(active=True,start_s=1.)),2.,10.1)['active'])
        for observation in (None,(10.,dict(active='true',start_s=1.)),(10.,dict(active=False)),
                            (9.,dict(active=True,start_s=1.)),(10.,dict(active=True,start_s=3.)),
                            (10.,dict(active=True,start_s=float('nan'))),(10.,dict(active=True,start_s=True))):
            self.assertFalse(referee_state(observation,2.,10.1)['active'])
        frozen=referee_state((10.,dict(active=True,start_s=1.,stop_s=1.8)),2.,10.1)
        self.assertEqual(frozen['stop_s'],1.8)
        for stop in (float('nan'),True,.5,3.):self.assertFalse(referee_state((10.,dict(active=True,start_s=1.,stop_s=stop)),2.,10.1)['active'])
        reactive=referee_state((10.,dict(active=True,start_s=1.,opponent_move_at_s=70.5)),2.,10.1)
        self.assertEqual(reactive['opponent_move_at_s'],70.5)
        self.assertNotIn('opponent_move_at_s',referee_state((10.,dict(active=True,start_s=1.,opponent_move_at_s='x')),2.,10.1))
    def test_old_header_does_not_get_a_new_half_second(self):
        self.assertTrue(command_is_fresh(10.,1.,1.49,10.01))
        self.assertFalse(command_is_fresh(10.,1.,1.51,10.02))
    def test_wall_lease_still_stops_a_stalled_clock(self):
        self.assertFalse(command_is_fresh(10.,1.,1.1,10.51))
    def test_future_header_waits_for_sim_clock(self):
        self.assertFalse(command_is_fresh(10.,1.02,1.,10.01))
        self.assertTrue(command_is_fresh(10.,1.02,1.03,10.02))
    def test_fresh_and_invalid_times(self):
        self.assertTrue(command_is_fresh(10.,1.,1.1,10.1))
        self.assertFalse(command_is_fresh(10.,1.,1.1,float('nan')))
    def test_camera_links_and_optical_basis(self):
        geometry=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
        cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
        mount=load_mount(ROOT/'johnny/config/lidar_mount.json')
        xml=ET.fromstring(generate(geometry,mount,cad))
        joints={j.attrib['name']:j for j in xml.findall('joint')}
        for name,pose in cad['camera_mounts'].items():
            with self.subTest(camera=name):
                link=joints[name+'_mount'];optical=joints[name+'_optical_mount']
                self.assertEqual(link.find('parent').attrib['link'],'base_link')
                self.assertEqual(optical.find('parent').attrib['link'],name)
                r=rotation([float(x) for x in link.find('origin').attrib['rpy'].split()])
                o=rotation([float(x) for x in optical.find('origin').attrib['rpy'].split()])
                composed=[[sum(r[i][k]*o[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
                expected=rotation(pose['rpy'])
                for i in range(3):
                    for j in range(3):self.assertAlmostEqual(composed[i][j],expected[i][j])
                # At level mounts: link +Z up, optical +Y down, optical +Z looks out.
                self.assertGreater(r[2][2],math.cos(math.radians(12)))
                self.assertLess(composed[2][1],-math.cos(math.radians(12)))
                self.assertLess(composed[2][2],0.)

if __name__=='__main__':unittest.main()
