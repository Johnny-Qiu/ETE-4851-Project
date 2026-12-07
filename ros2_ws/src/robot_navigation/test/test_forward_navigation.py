import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import math
from robot_navigation.parameters import render
from robot_navigation.forward_navigation import forward_parameters,forward_tree
from robot_navigation.events import Evader,Observation,wrap
from robot_description.geometry import turning_radius

ROOT=Path(__file__).resolve().parents[4]


class ForwardNavigation(unittest.TestCase):
    def test_backwards_start_uses_forward_arc_goals_and_stopped_handoffs(self):
        g=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text());core=Evader([(3.,3.)],align_radius=turning_radius(g),straight_approach=True)
        pose=(0.,0.,-2.2);self.assertEqual(core.tick(Observation(0.,pose)).state,'SCAN')  # 1 s cover scan at the start
        decision=core.tick(Observation(1.,pose))
        self.assertEqual(decision.state,'DEPLOY_ALIGN');self.assertIsNone(decision.velocity)
        dx,dy=decision.goal[0]-pose[0],decision.goal[1]-pose[1]
        self.assertGreater(dx*math.cos(pose[2])+dy*math.sin(pose[2]),0.)
        self.assertEqual(core.tick(Observation(1.,decision.goal,linear_speed_mps=.2)).goal,decision.goal)
        for i in range(4):
            decision=core.tick(Observation(2.+i,decision.goal))
            if decision.state=='DEPLOY_APPROACH':break
        self.assertEqual(decision.state,'DEPLOY_APPROACH')
        self.assertEqual(core.tick(Observation(7.,decision.goal,linear_speed_mps=.2)).goal,decision.goal)
        decision=core.tick(Observation(8.,(*decision.goal[:2],decision.goal[2]+.9)))
        self.assertEqual(decision.state,'DEPLOY');self.assertEqual(decision.goal[:2],core.hide)
        self.assertEqual(decision.speed_limit,.4)
        self.assertTrue(core.align_done)
        stuck=Evader([(3.,3.)],align_radius=turning_radius(g))
        stuck.tick(Observation(0.,pose));self.assertEqual(stuck.tick(Observation(55.,pose)).result,'deployment_deadline_missed')

    def test_alignment_only_hands_back_to_validated_navigation_without_staging(self):
        g=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text());core=Evader([(3.,3.)],align_radius=turning_radius(g),scan_turn_rad=0.)
        self.assertEqual(core.tick(Observation(0.,(0.,0.,-2.2))).state,'SCAN')
        decision=core.tick(Observation(1.,(0.,0.,-2.2)))
        for i in range(4):
            self.assertIsNone(decision.velocity)
            decision=core.tick(Observation(1.+i,decision.goal))
            if decision.state=='DEPLOY':break
        self.assertEqual(decision.state,'DEPLOY');self.assertEqual(decision.goal[:2],core.hide)
        self.assertTrue(core.approach_done)
        self.assertIsNone(decision.speed_limit)  # original validated cruise after alignment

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
