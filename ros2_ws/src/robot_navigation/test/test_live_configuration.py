import copy
import json
import math
from pathlib import Path
import unittest

from robot_navigation.bridge_math import relative_imu_quaternion
from robot_navigation.parameters import render,apply_tuning,event_parameters
from robot_navigation.pi_smoke import audit_document

ROOT=Path(__file__).resolve().parents[4]


class LiveConfiguration(unittest.TestCase):
    def setUp(self):
        self.geometry=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
        self.cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
        self.template=(ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text()

    def test_candidates_preserve_measured_radius_speed_and_no_crab(self):
        for name in ('responsive','dense','fast','fast_track','reversible','stopped'):
            spec=json.loads((ROOT/f'simulation/coppeliasim/runtime/candidate_{name}.json').read_text())
            for surface in ('grass','pavement'):
                params=render(self.template,self.geometry,self.cad,surface,spec)
                original=render(self.template,self.geometry,self.cad,surface)
                candidate=params['controller_server']['ros__parameters']['FollowPath']
                baseline=original['controller_server']['ros__parameters']['FollowPath']
                for key in ('vx_max','vx_min','vy_max','ackermann'):
                    self.assertEqual(candidate[key],baseline[key])
                self.assertEqual(params['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius'],original['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius'])
                self.assertTrue(all(row['passed'] for row in audit_document(params)))

    def test_cannot_override_geometry_or_silently_coerce_tuning_types(self):
        original=render(self.template,self.geometry,self.cad,'grass')
        for key,value in [('FollowPath.ackermann.min_turning_r',.1),('FollowPath.batch_size',True),('FollowPath.model_dt',.05)]:
            with self.assertRaises(ValueError):apply_tuning(copy.deepcopy(original),{'parameters':{'controller_server':{key:value}}})
        with self.assertRaises(ValueError):apply_tuning(copy.deepcopy(original),{'parameters':{'planner_server':{'GridBased.reverse_penalty':.5}}})
        for key,value in [('goal_checker.plugin','unreviewed::Checker'),('goal_checker.stateful',0),('goal_checker.trans_stopped_velocity',-.1)]:
            with self.assertRaises(ValueError):apply_tuning(copy.deepcopy(original),{'parameters':{'controller_server':{key:value}}})

    def test_relative_imu_removes_only_initial_world_yaw(self):
        initial=.7;change=.2
        # Raw upside-down sensor: world yaw followed by sensor roll pi.
        q=(math.cos((initial+change)/2),math.sin((initial+change)/2),0.,0.)
        transformed=relative_imu_quaternion(q,initial)
        yaw=math.atan2(2*(transformed[3]*transformed[2]+transformed[0]*transformed[1]),1-2*(transformed[1]**2+transformed[2]**2))
        self.assertAlmostEqual(yaw,change)
        self.assertAlmostEqual(sum(x*x for x in transformed),1.)
        self.assertAlmostEqual(transformed[2],0.)

    def test_simulated_trader_staging_uses_forward_paths_with_reversible_local_control(self):
        original=render(self.template,self.geometry,self.cad,'grass')
        configured=event_parameters(copy.deepcopy(original),trader_staging=True)
        planners=configured['planner_server']['ros__parameters']
        baseline=original['planner_server']['ros__parameters']['GridBased']
        self.assertEqual(planners['planner_plugins'],['GridBased','DockApproach'])
        self.assertEqual(planners['GridBased'],baseline)
        self.assertEqual(planners['DockApproach'],dict(baseline,motion_model_for_search='DUBIN'))
        self.assertEqual(configured['controller_server']['ros__parameters']['FollowPath'],
                         original['controller_server']['ros__parameters']['FollowPath'])
        self.assertNotIn('DockApproach',event_parameters(original)['planner_server']['ros__parameters'])

    def test_event_precision_does_not_replace_measured_motion_limits(self):
        original=render(self.template,self.geometry,self.cad,'grass')
        params=event_parameters(copy.deepcopy(original))
        controller=params['controller_server']['ros__parameters']
        self.assertEqual(controller['FollowPath'],original['controller_server']['ros__parameters']['FollowPath'])
        self.assertLessEqual(controller['staging_goal_checker']['xy_goal_tolerance'],.10)
        self.assertLessEqual(controller['staging_goal_checker']['yaw_goal_tolerance'],.06)
        self.assertFalse(controller['staging_goal_checker']['stateful'])
        self.assertTrue(all(row['passed'] for row in audit_document(params)))


if __name__=='__main__':unittest.main()
