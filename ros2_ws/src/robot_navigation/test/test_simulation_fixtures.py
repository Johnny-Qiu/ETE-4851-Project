import math
import unittest
from robot_navigation.simulation_fixtures import oracle_tags,oracle_track,route_state,shot_geometry,undock_travel
from robot_navigation.events import corners

POST=dict(id='fixture',opening=(0.,0.),outward=(1.,0.),yaw=math.pi,
          pocket_depth_m=.2032,pocket_width_m=.4064,depth_m=.4064,width_m=.8128)


class SimulationFixtures(unittest.TestCase):
    def test_turn_audit_starts_at_measured_reverse_stop_not_drifted_dock_yaw(self):
        beep=dict(role='trader',valid=True,completed=True,post='fixture',elapsed_s=1.)
        rows=[dict(t=11.,x=0.,y=0.,yaw=0.,v=0.,w=0.),dict(t=12.,x=-.8,y=0.,yaw=-.12,v=0.,w=0.)]
        for i in range(1,11):
            angle=-.12+math.pi/2*i/10
            rows.append(dict(t=12.+i,x=-.8+.4*(math.sin(angle)-math.sin(-.12)),y=-.4*(math.cos(angle)-math.cos(-.12)),yaw=angle,v=.08,w=.2))
        final=rows[-1];rows.append(dict(final,t=23.,v=0.,w=0.))
        rows.append(dict(final,t=24.,x=final['x']+.07*math.cos(final['yaw']),y=final['y']+.07*math.sin(final['yaw']),v=.07,w=0.))
        check=undock_travel(rows,[beep],10.,limit_m=.85,minimum_turn_rad=1.47)[0]
        self.assertTrue(check['passed']);self.assertAlmostEqual(check['observed_stopped_turn_rad'],math.pi/2)

    def test_retuned_departure_requires_stopped_quarter_turn_and_audits_handoff_reverse(self):
        beep=dict(role='trader',valid=True,completed=True,post='fixture',elapsed_s=1.)
        rows=[dict(t=11.,x=0.,y=0.,yaw=0.,v=0.,w=0.),dict(t=12.,x=-.8,y=0.,yaw=0.,v=0.,w=0.)]
        for i in range(1,11):
            angle=math.pi/2*i/10
            rows.append(dict(t=12.+i,x=-.8+.4*math.sin(angle),y=.4*(1-math.cos(angle)),yaw=angle,v=.08,w=.2))
        rows += [dict(t=23.,x=-.4,y=.4,yaw=math.pi/2,v=0.,w=0.),
                 dict(t=24.,x=-.4,y=.34,yaw=math.pi/2,v=-.06,w=0.),
                 dict(t=25.,x=-.4,y=.41,yaw=math.pi/2,v=.07,w=0.)]
        check=undock_travel(rows,[beep],10.,limit_m=.85,minimum_turn_rad=1.47)[0]
        self.assertTrue(check['forward_departure_verified']);self.assertTrue(check['stopped_turn_verified'])
        self.assertAlmostEqual(check['reverse_distance_m'],.86);self.assertFalse(check['passed'])
        # Reverse later in the route remains visible even after a valid handoff.
        rows.append(dict(t=26.,x=-.4,y=.2,yaw=math.pi/2,v=-.2,w=0.))
        check=undock_travel(rows,[beep],10.,limit_m=.9,minimum_turn_rad=1.47)[0]
        self.assertTrue(check['passed']);self.assertAlmostEqual(check['additional_route_reverse_m'],.21)

    def test_undock_cap_uses_physical_path_including_coast_and_lateral_motion(self):
        beep=dict(role='trader',valid=True,completed=True,post='fixture',elapsed_s=1.)
        for reverse,lateral,passed in ((.24,0.,True),(.252,0.,False),(.24,.10,False)):
            positions=[(0.,0.),(0.,0.),(-reverse,lateral),(-reverse+.03,lateral),(-reverse+.06,lateral)]
            samples=[dict(t=11.+i*.5,x=p[0],y=p[1],yaw=0.) for i,p in enumerate(positions)]
            check=undock_travel(samples,[beep],10.)[0]
            self.assertEqual(check['passed'],passed)
            self.assertAlmostEqual(check['reverse_distance_m'],math.hypot(reverse,lateral))

    def test_scenario_route_and_referee_time_are_explicit(self):
        scenario=dict(id='script',spawn_at_s=60.,move_at_s=90.,speed_mps=1.,points=[(3.,3.),(-.3,3.),(-.3,-.3)],
                      parked_yaw=-3*math.pi/4,length_m=.4,width_m=.25)
        self.assertIsNone(oracle_track(59.,scenario))
        self.assertEqual(oracle_track(80.,scenario).vx,0.)
        track=oracle_track(91.,scenario)
        self.assertEqual((track.x,track.y,track.vx,track.vy,track.seen),(2.,3.,-1.,0.,91.))
        self.assertEqual(route_state([(0,0),(1,0)],5),((1,0),(0.,0.),True))

    def test_tag_geometry_requires_scan_agreement_and_correct_face(self):
        # Nose 5 cm off the back wall; front wheels are inside the pocket.
        pose=(.0268,0.,math.pi);range_m=.23-.1397
        args=dict(nose_offset=.18,lidar_x=.1397,hfov_rad=math.radians(61),max_range_m=1.5)
        tag=oracle_tags(pose,10.,[POST],front_range=range_m,**args)['fixture']
        self.assertAlmostEqual(tag['back_wall_distance_m'],.05)
        self.assertTrue(tag['lidar_clear']);self.assertEqual(tag['seen'],10.)
        self.assertFalse(oracle_tags(pose,10.,[POST],front_range=None,**args)['fixture']['lidar_clear'])
        self.assertFalse(oracle_tags(pose,10.,[POST],front_range=range_m+.2,**args)['fixture']['lidar_clear'])
        self.assertFalse(oracle_tags((.0268,0.,0.),10.,[POST],front_range=range_m,**args))

    def test_referee_uses_exterior_gap_and_blocks_u_wall_not_opening(self):
        clear=shot_geometry((1.,0.,0.),(.2,0.,0.),(.4,.3),(.4,.25),[POST])
        self.assertTrue(clear['line_of_sight']);self.assertTrue(clear['within_rule_range'])
        self.assertAlmostEqual(clear['gap_m'],.4)
        blocked=shot_geometry((.2,0.,0.),(-.8,0.,0.),(.4,.3),(.4,.25),[POST])
        self.assertFalse(blocked['line_of_sight'])
        too_far=shot_geometry((2.,0.,0.),(.2,0.,0.),(.4,.3),(.4,.25),[POST])
        self.assertFalse(too_far['within_rule_range'])
        covered=shot_geometry((0.,0.,0.),(.8,0.,0.),(.4,.3),(.4,.25),[],[corners((.4,0.,.2),.1,.4)])
        self.assertTrue(covered['within_rule_range']);self.assertFalse(covered['line_of_sight'])
