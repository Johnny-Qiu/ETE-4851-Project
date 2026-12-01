"""Offline smoke-checker regression tests; never import rclpy or launch ROS."""
import copy
import json
from pathlib import Path
import unittest
import yaml
from robot_navigation.pi_smoke import audit_document, UniqueLoader, guarded_parameters

ROOT=Path(__file__).resolve().parents[4]
TEMPLATE=ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml'

class ParameterAudit(unittest.TestCase):
    def setUp(self):
        self.data=yaml.safe_load(TEMPLATE.read_text())
    def test_all_configured_parameters_covered(self):
        rows=audit_document(self.data)
        self.assertGreater(len(rows),50)
        self.assertTrue(all(r['passed'] for r in rows))
    def test_unknown_parameter_fails(self):
        self.data['controller_server']['ros__parameters']['FollowPath']['vx_mxa']=.5
        self.assertFalse(all(r['passed'] for r in audit_document(self.data)))
    def test_observation_sources_list_rejected(self):
        self.data['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']['observation_sources']=['scan']
        self.assertFalse(all(r['passed'] for r in audit_document(self.data)))
    def test_bool_is_not_double(self):
        self.data['controller_server']['ros__parameters']['FollowPath']['vx_max']=True
        self.assertFalse(all(r['passed'] for r in audit_document(self.data)))
    def test_duplicate_keys_rejected(self):
        with self.assertRaises(ValueError):yaml.load('a: 1\na: 2\n',Loader=UniqueLoader)
    def test_placeholder_wrong_location_fails(self):
        self.data['controller_server']['ros__parameters']['controller_frequency']='UNMEASURED_LOCK_RADIUS_M'
        self.assertFalse(all(r['passed'] for r in audit_document(self.data)))
    def test_private_smoke_does_not_mutate_production(self):
        geometry=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
        cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
        before=copy.deepcopy(self.data)
        private,gate=guarded_parameters(self.data,geometry,cad)
        self.assertEqual(self.data,before)
        self.assertIn('measurement present',gate)
        unknown=dict(geometry,steering_lock_angle_deg=None)
        unknown_private,unknown_gate=guarded_parameters(self.data,unknown,cad)
        self.assertIn('UNMEASURED_LOCK_ANGLE',unknown_gate)
        self.assertNotIn('min_turning_r',unknown_private['controller_server']['ros__parameters']['FollowPath']['ackermann'])
        self.assertEqual(self.data['controller_server']['ros__parameters']['FollowPath']['ackermann']['min_turning_r'],'UNMEASURED_LOCK_RADIUS_M')

if __name__=='__main__':unittest.main()