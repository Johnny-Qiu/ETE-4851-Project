import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from robot_navigation.parameters import render
from robot_navigation.forward_navigation import forward_parameters,forward_tree

ROOT=Path(__file__).resolve().parents[4]


class ForwardNavigation(unittest.TestCase):
    def test_forward_candidate_preserves_measured_caps_radius_and_baseline(self):
        g=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text());cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
        original=render((ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text(),g,cad,'grass')
        snapshot=json.dumps(original,sort_keys=True);result=forward_parameters(original)
        self.assertEqual(json.dumps(original,sort_keys=True),snapshot)
        before=original['controller_server']['ros__parameters']['FollowPath'];after=result['controller_server']['ros__parameters']['FollowPath']
        self.assertGreaterEqual(after['vx_min'],0.);self.assertLess(before['vx_min'],0.)
        self.assertEqual(after['vx_max'],before['vx_max']);self.assertEqual(after['ackermann'],before['ackermann'])
        self.assertEqual(result['planner_server']['ros__parameters']['GridBased']['motion_model_for_search'],'DUBIN')
        self.assertEqual(result['behavior_server']['ros__parameters']['behavior_plugins'],['wait'])

    def test_no_reverse_recovery_but_periodic_replanning_retained(self):
        path=forward_tree(ROOT/'ros2_ws/src/robot_navigation/config/navigate_ackermann.xml')
        tree=ET.parse(path)
        self.assertFalse(list(tree.iter('BackUp')));self.assertFalse(list(tree.iter('Spin')))
        self.assertTrue(tree.findall('.//RateController[@hz="1.0"]'))
        self.assertTrue(list(tree.iter('Wait')));self.assertTrue(list(tree.iter('FollowPath')))
