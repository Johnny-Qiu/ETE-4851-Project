"""Roadmap S1 candidate A: pre-staging waypoint before the staging goal."""
import json
import math
import os
from pathlib import Path
import unittest
from unittest import mock

from robot_navigation.event_common import BOUND, Observation, Track, distance
from robot_navigation import trader
from robot_navigation.trader import TradingPost

ROOT=Path(__file__).resolve().parents[4]
POSTS=json.loads((ROOT/'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())
POST4=next(p for p in POSTS if p['id']=='post_4')


def core(distance_m=trader.PRESTAGE_DISTANCE_M,posts=(POST4,),**kw):
    return TradingPost((0,0),list(posts),prestage_distance_m=distance_m,**kw)


class Prestage(unittest.TestCase):
    def test_waypoint_is_on_the_staging_axis_inside_the_field(self):
        t=core();x,y,yaw=t.prestage_pose(POST4);sx,sy,syaw=POST4['staging']
        self.assertAlmostEqual(distance((x,y),(sx,sy)),trader.PRESTAGE_DISTANCE_M)
        self.assertEqual(yaw,syaw)
        # Further out than staging along the outward normal, and well inside the boundary.
        nx,ny=POST4['outward']
        self.assertGreater((x-sx)*nx+(y-sy)*ny,0)
        for p in POSTS:
            px,py,_=t.prestage_pose(p)
            self.assertLess(max(abs(px),abs(py)),BOUND-3)

    def test_far_start_goes_to_waypoint_first(self):
        t=core();d=t.tick(Observation(0,(0.,0.,0.)))
        self.assertEqual(d.state,'GO_TO_POST')
        self.assertEqual(d.result,'prestage')
        self.assertEqual(d.goal_checker,'staging_goal_checker')
        self.assertEqual(d.goal,t.prestage_pose(POST4))

    def test_switch_needs_both_capture_radius_and_heading(self):
        t=core();t.tick(Observation(0,(0.,0.,0.)))
        wx,wy,wyaw=t.prestage_pose(POST4);r=trader.PRESTAGE_CAPTURE_M
        # Inside the radius but facing the wrong way: keep the waypoint.
        self.assertEqual(t.tick(Observation(5,(wx,wy,wyaw+trader.PRESTAGE_HEADING_RAD+.1))).result,'prestage')
        # Aligned but outside the radius: keep the waypoint.
        self.assertEqual(t.tick(Observation(6,(wx-(r+.1)/math.sqrt(2),wy-(r+.1)/math.sqrt(2),wyaw))).result,'prestage')
        d=t.tick(Observation(7,(wx+.3,wy+.3,wyaw+.2)))
        self.assertEqual(d.result,'')
        self.assertEqual(d.goal,tuple(POST4['staging']))
        self.assertEqual(d.speed_limit,trader.FINAL_APPROACH_SPEED_MPS)
        # Once switched, drifting back out does not return to the waypoint.
        self.assertEqual(t.tick(Observation(8,(0.,0.,0.))).goal,tuple(POST4['staging']))

    def test_timeout_falls_back_to_direct_staging(self):
        t=core();t.tick(Observation(0,(0.,0.,0.)))
        self.assertEqual(t.tick(Observation(trader.PRESTAGE_TIMEOUT_S,(0.,0.,0.))).result,'prestage')
        d=t.tick(Observation(trader.PRESTAGE_TIMEOUT_S+.1,(0.,0.,0.)))
        self.assertEqual(d.goal,tuple(POST4['staging']))

    def test_near_staging_skips_waypoint(self):
        sx,sy,syaw=POST4['staging']
        t=core();d=t.tick(Observation(0,(sx-.6,sy-.6,syaw)))
        self.assertEqual(d.goal,tuple(POST4['staging']))
        self.assertEqual(d.result,'')
        d=core().tick(Observation(0,(sx+.3,sy,syaw)))
        self.assertEqual(d.speed_limit,.2)

    def test_next_post_starts_a_fresh_waypoint(self):
        post1=next(p for p in POSTS if p['id']=='post_1')
        t=core(posts=(POST4,post1));first=t.order[0];other=t.order[1]
        t.tick(Observation(0,(0.,0.,0.)))
        t.tick(Observation(trader.PRESTAGE_TIMEOUT_S+1,(0.,0.,0.)))
        t.order.pop(0)
        d=t.tick(Observation(100,(0.,0.,0.)))
        self.assertEqual(d.result,'prestage')
        self.assertEqual(d.goal,t.prestage_pose(t.posts[other]))
        self.assertNotEqual(first,other)

    def test_off_gives_previous_goal_and_speed(self):
        for t in (core(None),):
            d=t.tick(Observation(0,(0.,0.,0.)))
            self.assertEqual((d.state,d.goal,d.speed_limit,d.result),('GO_TO_POST',tuple(POST4['staging']),1.,''))
        for value in ('off','0','none','false'):
            with mock.patch.dict(os.environ,{'TRADER_PRESTAGE':value}):
                self.assertIsNone(TradingPost((0,0),[POST4]).prestage_distance_m)
        with mock.patch.dict(os.environ,{'TRADER_PRESTAGE':'1.5'}):
            self.assertEqual(TradingPost((0,0),[POST4]).prestage_distance_m,1.5)
        with mock.patch.dict(os.environ,{},clear=True):
            self.assertIsNone(TradingPost((0,0),[POST4]).prestage_distance_m)  # default off since 12-11 (Johnny)
        for bad in (0,-1.,math.nan,math.inf):
            with self.assertRaises(ValueError):core(bad)

    def test_occupied_reorder_and_attempted_unchanged(self):
        """With occupied_wait_s=0 (no wait beside the lane, test_trader_traffic.py) the old blocked-post rules hold."""
        post1=next(p for p in POSTS if p['id']=='post_1')
        core=lambda distance_m,posts=(POST4,):globals()['core'](distance_m,posts,occupied_wait_s=0)
        for distance_m in (None,trader.PRESTAGE_DISTANCE_M):
            # Occupied with more than one post left, or blocked > 5 s: REORDER.
            t=core(distance_m,(POST4,post1));first=t.order[0]
            d=t.tick(Observation(0,(0.,0.,0.),occupied_posts={first}))
            self.assertEqual(d.state,'REORDER');self.assertEqual(t.order[-1],first)
            t=core(distance_m,(POST4,post1))
            self.assertEqual(t.tick(Observation(0,(0.,0.,0.),blocked_for=6)).state,'REORDER')
            # Last post occupied, robot far away: crawl to staging (never the waypoint).
            t=core(distance_m)
            d=t.tick(Observation(0,(0.,0.,0.),occupied_posts={'post_4'}))
            self.assertEqual((d.state,d.goal,d.speed_limit,d.result),('GO_TO_POST',tuple(POST4['staging']),.2,''))
            # Last post occupied with the other robot within 0.35 m: ATTEMPTED.
            sx,sy,syaw=POST4['staging']
            t=core(distance_m)
            d=t.tick(Observation(0,(sx,sy,syaw),occupied_posts={'post_4'},tracks=[Track('r',sx+.45,sy,yaw=syaw)]))
            self.assertEqual(d.state,'ATTEMPTED');self.assertIn('post_4',t.attempted)



class SimpleFollowerSettings(unittest.TestCase):
    """controller:=simple (2026-12-08 trader2d realcar car mode): the prestage heading follows goal_follower's yaw_tol,
    and an optional speed floor keeps a car whose minimum throttle stalls moving in DOCK / the departure."""

    def test_simple_heading_covers_follower_yaw_tol(self):
        from robot_navigation.goal_follower import FollowerConfig
        self.assertGreaterEqual(trader.PRESTAGE_HEADING_SIMPLE_RAD,FollowerConfig().yaw_tol)

    def test_simple_heading_captures_what_the_follower_calls_reached(self):
        # 0.5: follower SUCCEEDED (< 0.6), default Trader kept the waypoint and event_node re-sent it;
        # 0.7: follower would back up for its own yaw retry, the simple Trader moves on to staging first
        for off in (.5,.7):
            for heading,expected in ((trader.PRESTAGE_HEADING_RAD,'prestage'),(trader.PRESTAGE_HEADING_SIMPLE_RAD,'')):
                t=core(prestage_heading_rad=heading);t.tick(Observation(0,(0.,0.,0.)))
                wx,wy,wyaw=t.prestage_pose(POST4)
                self.assertEqual(t.tick(Observation(5,(wx,wy,wyaw+off))).result,expected)

    def floored(self,velocity,floor):
        t=core(min_request_mps=floor)
        with mock.patch.object(t,'_tick',return_value=trader.Decision('DOCK',velocity=velocity)):
            return t.tick(Observation(0,(0.,0.,0.))).velocity

    def test_request_floor_keeps_curvature(self):
        v,w=self.floored((.08,.04),.25)
        self.assertAlmostEqual(v,.25);self.assertAlmostEqual(w/v,.5)
        v,w=self.floored((-.08,.04),.25)
        self.assertAlmostEqual(v,-.25);self.assertAlmostEqual(w/v,-.5)
        self.assertEqual(self.floored((.4,.1),.25),(.4,.1))       # already above the floor
        self.assertEqual(self.floored((0.,0.),.25),(0.,0.))       # stop stays a stop
        self.assertEqual(self.floored((.08,.04),0.),(.08,.04))    # off

    def test_request_floor_raises_the_speed_limit(self):
        for floor,expected in ((.25,.25),(0.,.2)):
            t=core(min_request_mps=floor)
            with mock.patch.object(t,'_tick',return_value=trader.Decision('GO_TO_POST',goal=(1.,1.,0.),speed_limit=.2)):
                self.assertEqual(t.tick(Observation(0,(0.,0.,0.))).speed_limit,expected)

    def test_request_floor_env_default_off(self):
        with mock.patch.dict(os.environ,{'TRADER_MIN_REQUEST':''}):
            self.assertEqual(core().min_request_mps,0.)
        with mock.patch.dict(os.environ,{'TRADER_MIN_REQUEST':'0.25'}):
            self.assertEqual(core().min_request_mps,.25)

if __name__=='__main__':
    unittest.main()
