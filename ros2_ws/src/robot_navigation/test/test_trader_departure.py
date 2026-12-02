import json
import math
from pathlib import Path
import unittest
from robot_navigation.parameters import render
from robot_navigation.trader_departure import departure_policy
from robot_navigation.events import TradingPost,Observation

ROOT=Path(__file__).resolve().parents[4]


class TraderDeparture(unittest.TestCase):
    def setUp(self):
        geometry=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text());cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
        params=render((ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text(),geometry,cad)
        footprint=json.loads(params['local_costmap']['local_costmap']['ros__parameters']['footprint'])
        size=(2*max(abs(p[0]) for p in footprint),2*max(abs(p[1]) for p in footprint))
        posts=json.loads((ROOT/'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())
        self.geometry=geometry;self.posts=posts;self.policy=departure_policy(geometry,size,posts)

    def test_source_derived_bound_covers_turn_and_retains_steering_authority(self):
        policy=self.policy
        self.assertEqual(policy['reverse_target_m'],.8);self.assertEqual(policy['reverse_limit_m'],.85)
        self.assertLess(policy['reverse_cutoff_m'],policy['reverse_target_m'])
        self.assertGreater(policy['worst_effective_turn_radius_m'],policy['turn_radius_m'])
        self.assertGreater(policy['stopped_hold_s'],self.geometry['steering_center_to_lock_s'])
        self.assertGreaterEqual(policy['tangent_distance_m'],max(p['width_m']/2 for p in self.posts)+policy['footprint_radius_m']+policy['clearance_margin_m'])
        # Independent support bound over both turn signs/all headings; reserve
        # is conservative because the entire footprint sits in its radial disk.
        for i in range(101):
            rotation=math.pi/2*i/100
            progress=policy['worst_effective_turn_radius_m']*(math.sin(rotation+policy['heading_error_bound_rad'])+math.sin(policy['heading_error_bound_rad']))
            clearance=policy['dock_center_min_m']+policy['reverse_cutoff_m']-progress-policy['footprint_radius_m']
            self.assertGreaterEqual(clearance,policy['clearance_margin_m'])

    def test_reverse_stop_turn_stop_before_next_post_or_exit(self):
        post=self.posts[0];policy=self.policy
        core=TradingPost((0.,0.),[post],self.geometry['wheelbase_m'],self.geometry['track_width_m'],departure_policy=policy)
        core.state='UNDOCK';core.undock_start=(0.,0.,post['yaw']);nx,ny=post['outward']
        pose=(nx*(policy['reverse_cutoff_m']+.001),ny*(policy['reverse_cutoff_m']+.001),post['yaw'])
        self.assertEqual(core.tick(Observation(1.,pose,linear_speed_mps=-.08)).state,'UNDOCK_STOP')
        self.assertEqual(len(core.order),1)
        core.tick(Observation(1.04,pose));core.tick(Observation(1.08,pose,linear_speed_mps=-.05))
        self.assertIsNone(core.stop_since)
        core.tick(Observation(1.12,pose));turn=core.tick(Observation(1.12+policy['stopped_hold_s']+.01,pose))
        self.assertEqual(turn.state,'DEPART_TURN');self.assertGreater(turn.velocity[0],0.)
        turned=(*pose[:2],pose[2]+core.departure_direction*math.pi/2)
        self.assertEqual(core.tick(Observation(9.,turned,linear_speed_mps=.08)).state,'DEPART_STOP')
        self.assertEqual(len(core.order),1)
        core.tick(Observation(9.04,turned));pull=core.tick(Observation(9.04+policy['stopped_hold_s']+.01,turned))
        self.assertEqual(pull.state,'DEPART_PULL');self.assertEqual(len(core.order),1)
        pulled=(turned[0]+policy['tangent_distance_m']*math.cos(turned[2]),turned[1]+policy['tangent_distance_m']*math.sin(turned[2]),turned[2])
        target=core.departure_destination
        aligned=(*pulled[:2],math.atan2(target[1]-pulled[1],target[0]-pulled[0]))
        self.assertEqual(core.tick(Observation(13.,aligned,linear_speed_mps=.08)).state,'DEPART_CLEAR_STOP')
        core.tick(Observation(13.04,aligned));done=core.tick(Observation(13.04+policy['stopped_hold_s']+.01,aligned))
        self.assertEqual(done.state,'DEPART_COMPLETE');self.assertFalse(core.order)
        self.assertEqual(core.tick(Observation(14.,aligned)).state,'EXIT')

    def test_alignment_cannot_release_navigation_before_post_is_clear(self):
        post=self.posts[0];core=TradingPost((0.,0.),[post],departure_policy=self.policy)
        core.state='DEPART_ALIGN';core.departure_destination=(0.,0.,0.)
        ox,oy=post['opening'];pose=(ox,oy,math.atan2(-oy,-ox))
        decision=core.tick(Observation(10.,pose))
        self.assertEqual(decision.state,'DEPART_WAIT_CLEARANCE');self.assertEqual(decision.velocity,(0.,0.))
        self.assertTrue(core.order)
