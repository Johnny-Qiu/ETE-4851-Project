import json
import math
from pathlib import Path
import unittest

from robot_navigation.calibration import Plant, profile, interpolate, steps_due
from robot_navigation.events import (Evader,Hunter,TradingPost,Observation,Track,
                                      plan_posts,corners,exterior_gap)
from robot_navigation.bt_defaults import ackermann_replanning_tree

ROOT=Path(__file__).resolve().parents[4]
GEOMETRY=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
POSTS=json.loads((ROOT/'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())


class Calibration(unittest.TestCase):
    def test_requires_explicit_unmeasured_steering_assumption(self):
        unknown=dict(GEOMETRY,steering_center_to_lock_s=None)
        with self.assertRaises(ValueError):profile(unknown)
        self.assertFalse(profile(unknown,'grass',.3)['steering_speed_measured'])

    def test_measured_j6_overrides_provisional_fallback(self):
        for fallback in (None,.3,.5):
            p=profile(GEOMETRY,'grass',fallback)
            self.assertTrue(p['steering_speed_measured'])
            self.assertEqual(p['steering_center_to_lock_s'],GEOMETRY['steering_center_to_lock_s'])

    def test_both_surfaces_acceleration_and_full_speed_coast(self):
        for surface in ('pavement','grass'):
            for direction in (-1,1):
                p=profile(GEOMETRY,surface,.3)
                plant=Plant(p)
                for i in range(50):plant.step(direction,.01)
                self.assertAlmostEqual(plant.velocity,direction*.9*p['max_speed_mps'])
                for i in range(200):plant.step(direction,.01)
                start=plant.distance
                for i in range(100):plant.step(0.,.01)
                self.assertEqual(plant.velocity,0.)
                self.assertAlmostEqual(abs(plant.distance-start),p['coast_stop_distance_m'],places=4)
                self.assertAlmostEqual(abs(plant.front_extra),.07)

    def test_measured_samples_reverse_and_no_slip_below_75_percent(self):
        for surface in ('pavement','grass'):
            p=profile(GEOMETRY,surface,.3)
            for throttle,speed in p['throttle_speed_mps']:
                self.assertEqual(interpolate(p['throttle_speed_mps'],throttle),speed)
                self.assertEqual(interpolate(p['throttle_speed_mps'],-throttle),-speed)
            plant=Plant(p)
            for i in range(100):plant.step(.5,.01)
            self.assertEqual(plant.front_extra,0.)

    def test_wall_pacing_not_command_frequency(self):
        sim=0.
        for tick in range(1,251):
            due=steps_due(tick*.04,sim,.01)
            sim+=due*.01
        self.assertAlmostEqual(sim,10.)
        self.assertEqual(steps_due(10.5,10.,.01),8)
        self.assertEqual(steps_due(.01,.02,.01),0)


class EventRules(unittest.TestCase):
    def test_gap_uses_exterior_and_oriented_footprints(self):
        self.assertAlmostEqual(exterior_gap(corners((0,0,0),.4,.2),corners((1,0,0),.4,.2)),.6)
        self.assertEqual(exterior_gap(corners((0,0,0),.4,.2),corners((0,0,math.pi/4),.4,.2)),0)

    def test_evader_waits_the_stationary_minute_then_leaves_unseen(self):
        e=Evader();p=(*e.hide,e.hide_yaw)
        self.assertEqual(e.tick(Observation(10,p)).state,'HIDE')
        self.assertEqual(e.tick(Observation(69,p)).state,'HIDE')   # stationary minute from arrival
        self.assertEqual(e.tick(Observation(70.1,p)).state,'FLEE') # Hunter not in view: leave now
        self.assertEqual(e.tick(Observation(75,(-.1,-.1,0))).result,'extracted')

    def test_evader_waits_with_hunter_in_view_then_leaves_by_the_deadline(self):
        e=Evader();p=(*e.hide,e.hide_yaw);e.tick(Observation(10,p))
        parked=lambda t:Track('hunter',-.5,-.5,seen=t)  # guarding the centre: no safe route
        self.assertEqual(e.tick(Observation(80,p,tracks=[parked(80)])).state,'HIDE')
        out=e.tick(Observation(126,p,tracks=[parked(126)]))  # arrive + 120 - 5 s
        self.assertTrue(out.state.startswith('FLEE'));self.assertIsNone(out.velocity)  # moving off (v5 may stall, never parked)

    def test_evader_only_leaves_the_stationary_minute_when_discovered(self):
        e=Evader();p=(*e.hide,e.hide_yaw);e.tick(Observation(10,p))
        parked=Track('hunter',3.5,.2,seen=63)  # 3.3 m away but not coming: not discovered
        self.assertEqual(e.tick(Observation(63,p,tracks=[parked])).state,'HIDE')
        coming=lambda t,y:Track('hunter',3.5,y,vy=1.,seen=t,moving_for=1)
        self.assertEqual(e.tick(Observation(64,p,tracks=[coming(64,.5)])).state,'HIDE')  # < 1 s approaching
        out=e.tick(Observation(65.1,p,tracks=[coming(65.1,1.6)]))
        self.assertTrue(out.state.startswith('FLEE'))
        # v4 ran west toward II; v5 may stall (back away first). Either way the goal is not toward the Hunter.
        self.assertGreater(math.dist(out.goal[:2],(3.5,1.6)),math.dist(p[:2],(3.5,1.6)))

    def test_cover_is_not_a_hunter_and_waits_for_the_stationary_minute(self):
        e=Evader([(3.,3.)]);p=(*e.hide,e.hide_yaw)
        self.assertEqual(e.tick(Observation(10,p)).state,'HIDE')
        cover=Track('cover',3.,3.,seen=63,grey_block=True)
        self.assertEqual(e.tick(Observation(63,p,tracks=[cover])).state,'HIDE')
        # The car's LiDAR tracker never sets grey_block: a plain track on the known cover is its face, not the Hunter
        # (CoppeliaSim C2 2026-12-08). One beside the cover is.
        face=Track('face',3.,3.,seen=63.5)
        self.assertEqual(e.tick(Observation(63.5,p,tracks=[cover,face])).state,'HIDE')
        hunter=Track('hunter',2.5,2.5,seen=64)
        self.assertIn(e.tick(Observation(64,p,tracks=[cover,hunter])).state,('FLEE','FLEE_BACKOUT'))  # nose-in hide backs out first

    def test_evader_stationary_timer_waits_for_measured_stop(self):
        e=Evader();pose=(*e.hide,math.atan2(-e.hide[1],-e.hide[0]))
        for v,w in ((.2,0.),(0.,.1)):
            self.assertEqual(e.tick(Observation(10,pose,linear_speed_mps=v,angular_speed_rps=w)).state,'DEPLOY')
            self.assertIsNone(e.arrive)
        self.assertEqual(e.tick(Observation(11,pose)).state,'HIDE');self.assertEqual(e.arrive,11)

    def test_evader_selects_clear_crossing_when_hunter_parks_on_old_goal(self):
        e=Evader();e.state='FLEE'
        hunter=Track('blocking_hunter',-.3,-.3,seen=100)
        decision=e.tick(Observation(100,(3.5,-.1,-math.pi/2),tracks=[hunter]))
        self.assertTrue(decision.state.startswith('FLEE'))  # v5 may stall first; the planned crossing is still clear
        end=e.route[-1]
        self.assertLess(end[0],0);self.assertLess(end[1],0)
        self.assertGreater(math.dist(end,hunter.xy),1.)

    def test_hunter_requires_fresh_closing_and_clear_sight(self):
        hunter=Hunter()
        hunter.shot_back_m=0.  # exact track centre here; shot_back_m corrects the LiDAR face-centroid bias
        def observation(now,x,los=True):
            return Observation(now,(0,0,0),tracks=[Track('evader',x,0,seen=now,moving_for=1)],line_of_sight=lambda a,b:los)
        self.assertEqual(hunter.tick(observation(63,.85)).beep_s,0)
        self.assertEqual(hunter.tick(observation(63.1,.77,False)).beep_s,0)
        self.assertEqual(hunter.tick(observation(63.2,.75)).beep_s,.5)
        self.assertEqual(hunter.tick(observation(63.3,.65)).beep_s,0)
        self.assertEqual(hunter.tick(observation(63.8,.65)).beep_s,0) # no closing
        self.assertEqual(hunter.tick(observation(63.9,.64)).beep_s,.5)
        self.assertEqual(hunter.tick(observation(64.5,.55)).beep_s,.5)
        self.assertEqual(hunter.tick(observation(65.1,.5)).beep_s,0)
        self.assertEqual(len(hunter.shots),3)
        stale=Observation(66,(0,0,0),tracks=[Track('old',.5,0,seen=65)])
        self.assertEqual(hunter.tick(stale).state,'REACQUIRE')  # remembered, not shot at
        stale=Observation(65.1+hunter.memory_s+.1,(0,0,0),tracks=[Track('old',.5,0,seen=65)])
        self.assertEqual(hunter.tick(stale).state,'SEARCH')

    def test_hunter_cannot_spin_or_sweep_perimeter(self):
        # Search starts at once toward a ring viewpoint, well inside the field.
        h=Hunter();out=h.tick(Observation(64,(0,0,0)))
        self.assertIsNotNone(out.goal);self.assertLess(max(abs(v) for v in out.goal[:2]),8)

    def test_hunter_approaches_a_clear_standoff_not_the_occupied_centre(self):
        hunter=Hunter(length=.4,width=.3)
        target=Track('stationary',2.,2.,yaw=-3*math.pi/4,seen=64)
        goal=hunter.tick(Observation(64,(0,0,0),tracks=[target])).goal
        gap=exterior_gap(corners(goal,.4,.3),corners((*target.xy,target.yaw),target.length,target.width))
        self.assertGreater(gap,.2);self.assertLess(gap,.4)

    def test_hunter_stops_through_beep_even_if_target_disappears(self):
        hunter=Hunter()
        hunter.shot_back_m=0.  # exact track centre here; shot_back_m corrects the LiDAR face-centroid bias
        for now,x in ((63.,.85),(63.1,.75)):
            out=hunter.tick(Observation(now,(0,0,0),tracks=[Track('evader',x,0.,seen=now)],line_of_sight=lambda a,b:True))
        self.assertEqual(out.beep_s,.5)
        waiting=hunter.tick(Observation(63.4,(0,0,0)))
        self.assertEqual(waiting.velocity,(0.,0.));self.assertIsNone(waiting.goal);self.assertEqual(waiting.beep_s,0.)

    def test_all_24_orders_and_outward_post_openings(self):
        from itertools import permutations
        estimate,order=plan_posts((0,0),POSTS)
        self.assertEqual(len(list(permutations(POSTS))),24)
        self.assertEqual(set(order),{p['id'] for p in POSTS})
        self.assertGreater(estimate,60);self.assertLess(estimate,180)
        for p in POSTS:
            self.assertGreater(sum(a*b for a,b in zip(p['center'],p['outward'])),0)

    def test_docking_needs_tag_lidar_wheels_and_continuous_beep(self):
        p=POSTS[0];t=TradingPost((0,0),[p]);t.state='DOCK'
        nx,ny=p['outward'];ox,oy=p['opening'];pose=(ox+nx*.01,oy+ny*.01,p['yaw'])
        self.assertTrue(t.wheels_inside(pose,p))
        self.assertEqual(t.tick(Observation(10,pose)).state,'DOCK_WAIT_PERCEPTION')
        tags={p['id']:dict(seen=10,back_wall_distance_m=.05,lateral_m=0,yaw_error_rad=0,lidar_clear=True)}
        self.assertEqual(t.tick(Observation(10,pose,tags=tags)).beep_s,.5)
        self.assertFalse(t.visited)
        self.assertEqual(t.tick(Observation(10.2,tuple(p['staging']),tags=tags)).state,'TRADE_INVALID')
        self.assertFalse(t.visited)

    def test_staging_handoff_requires_bounded_pose_and_a_stopped_car(self):
        p=POSTS[0];pose=tuple(p['staging']);tags={p['id']:dict(seen=10,back_wall_distance_m=.8,lateral_m=0,yaw_error_rad=0,lidar_clear=True)}
        for position,v,w in [((pose[0]+.45,pose[1],pose[2]),0.,0.),(pose,.25,0.),(pose,0.,.5)]:
            t=TradingPost((0,0),[p]);decision=t.tick(Observation(10,position,tags=tags,linear_speed_mps=v,angular_speed_rps=w))
            self.assertEqual(decision.state,'GO_TO_POST')
            self.assertEqual(decision.goal_checker,'staging_goal_checker')
        for v,w in ((.1,0.),(0.,.1)):
            t=TradingPost((0,0),[p])
            moving=Observation(10,pose,tags=tags,linear_speed_mps=v,angular_speed_rps=w)
            for obs in (moving,moving,Observation(10,pose)):
                decision=t.tick(obs)
                self.assertEqual(decision.state,'STAGE_STOP')
                self.assertEqual(decision.velocity,(0.,0.))
            self.assertEqual(t.tick(Observation(10,pose,tags=tags)).state,'DOCK')

    def test_outer_corrective_heading_and_inner_guard_on_both_sides(self):
        post=POSTS[0]
        for sign in (-1,1):
            core=TradingPost((0,0),[post])
            core.state='DOCK'
            # Rounded from seed 1's first REALIGN at post_1, plus the mirror case.
            tag=dict(seen=10,back_wall_distance_m=.64,lateral_m=sign*.07,
                     yaw_error_rad=-sign*.154,lidar_clear=True)
            observation=Observation(10,tuple(post['staging']),tags={post['id']:tag})
            self.assertEqual(core.tick(observation).state,'DOCK')
            tag['back_wall_distance_m']=.34
            self.assertEqual(core.tick(observation).state,'REALIGN')

    def test_tag_servo_accepts_outer_offset_but_requires_alignment_before_entry(self):
        p=POSTS[0];pose=tuple(p['staging'])
        for gap,state in ((.8,'DOCK'),(.25,'REALIGN')):
            t=TradingPost((0,0),[p]);t.state='DOCK'
            tags={p['id']:dict(seen=10,back_wall_distance_m=gap,lateral_m=.08,yaw_error_rad=.05,lidar_clear=True)}
            self.assertEqual(t.tick(Observation(10,pose,tags=tags)).state,state)

    def test_successful_trade_and_short_undock_then_exit(self):
        p=POSTS[0];t=TradingPost((0,0),[p]);t.state='DOCK'
        nx,ny=p['outward'];ox,oy=p['opening'];pose=(ox+nx*.01,oy+ny*.01,p['yaw'])
        tags={p['id']:dict(seen=10,back_wall_distance_m=.05,lateral_m=0,yaw_error_rad=0,lidar_clear=True)}
        t.tick(Observation(10,pose,tags=tags))
        self.assertEqual(t.tick(Observation(10.6,pose)).state,'UNDOCK')
        self.assertIn(p['id'],t.visited)
        self.assertEqual(t.tick(Observation(11,(pose[0]+nx*.230,pose[1]+ny*.230,pose[2]))).velocity,(-.08,0.))
        self.assertEqual(t.tick(Observation(11.1,(pose[0]+nx*.251,pose[1]+ny*.251,pose[2]))).state,'UNDOCK_COMPLETE')
        self.assertFalse(t.tick(Observation(12,pose)).geofence)
        out=t.tick(Observation(20,(15.2,0,0)))
        self.assertEqual(out.state,'DONE');self.assertIn('pending_penalty',out.result)

    def test_occupied_final_post_attempt_does_not_score(self):
        p=POSTS[0];t=TradingPost((0,0),[p]);pose=tuple(p['staging'])
        busy=lambda now:Observation(now,pose,occupied_posts={p['id']},tracks=[Track('robot',pose[0]+.5,pose[1],seen=now)])
        # the Trader first waits OCCUPIED_WAIT_S for the robot to leave (TRADER_ROADMAP K2), then makes the attempt
        self.assertEqual(t.tick(busy(10)).state,'WAIT_POST')
        out=t.tick(busy(10+t.occupied_wait_s+.1))
        self.assertEqual(out.result,'blocked_attempt_not_trade');self.assertFalse(t.visited)

    def test_exit_goal_fits_map_and_geofence_is_closed(self):
        from PIL import Image
        from robot_navigation.events import nearest_exit
        folder=ROOT/'simulation/coppeliasim/maps'
        fenced=Image.open(folder/'events34_geofence.pgm');open_map=Image.open(folder/'events34.pgm')
        def pixel(x,y):return int((x+16)/.05),639-int((y+16)/.05)
        self.assertEqual(fenced.getpixel(pixel(15,0)),0)
        self.assertEqual(open_map.getpixel(pixel(15,0)),254)
        goal=nearest_exit((12,0,0))
        self.assertLess(max(abs(goal[0]),abs(goal[1])),16)

    def test_packaged_recovery_omits_spin_and_limits_backup(self):
        import xml.etree.ElementTree as ET
        tree=ET.parse(ROOT/'ros2_ws/src/robot_navigation/config/navigate_ackermann.xml')
        self.assertFalse(tree.findall('.//Spin'))
        self.assertTrue(tree.findall('.//RateController[@hz="1.0"]'))
        self.assertTrue(all(float(n.attrib['backup_dist'])<=.25 for n in tree.findall('.//BackUp')))


if __name__=='__main__':unittest.main()
