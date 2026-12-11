"""Action/map races must release command authority and keep the requested fence."""
from concurrent.futures import Future
from types import SimpleNamespace
import unittest
import time
from unittest.mock import Mock

try:
    from robot_navigation.event_node import EventNode
    from std_msgs.msg import String
except ImportError:
    EventNode=None


def done(value):
    future=Future();future.set_result(value);return future


def logger():return SimpleNamespace(error=Mock(),warning=Mock())


@unittest.skipIf(EventNode is None,'requires Lyrical ROS dependencies')
class EventLifecycle(unittest.TestCase):
    def test_forward_candidate_final_authority_blocks_reverse_crab_and_nan(self):
        from geometry_msgs.msg import TwistStamped
        stub=SimpleNamespace(forward_only=True,allow_crab_nav=False,crab_lock=None);msg=TwistStamped();msg.twist.linear.x=.5
        self.assertTrue(EventNode.nav_allowed(stub,msg))
        msg.twist.linear.x=-.5;self.assertFalse(EventNode.nav_allowed(stub,msg))
        stub.forward_only=False;self.assertTrue(EventNode.nav_allowed(stub,msg))
        msg.twist.linear.y=.1;self.assertFalse(EventNode.nav_allowed(stub,msg))
        msg.twist.linear.y=0.;msg.twist.angular.z=float('nan');self.assertFalse(EventNode.nav_allowed(stub,msg))

    def test_finished_goal_cannot_keep_forwarding_old_commands(self):
        for status in (4,5,6):
            stub=SimpleNamespace(goal_future=None,goal_handle=object(),goal_result_future=done(SimpleNamespace(status=status)),
                                 goal_key=(1,2,0),nav_command=object(),zero=Mock(),get_logger=logger)
            EventNode.update_goal(stub)
            stub.zero.assert_called_once()
            self.assertIsNone(stub.nav_command)
            self.assertIsNone(stub.goal_handle)
            self.assertIsNone(stub.goal_key)  # permits a fresh request after an abort

    def test_new_goal_discards_commands_from_previous_goal(self):
        result=Future();handle=SimpleNamespace(accepted=True,get_result_async=lambda:result)
        stub=SimpleNamespace(goal_future=done(handle),goal_handle=None,goal_result_future=None,
                             goal_key=(1,2,0),nav_command=object(),zero=Mock(),get_logger=logger)
        EventNode.update_goal(stub)
        self.assertIs(stub.goal_handle,handle)
        self.assertIsNone(stub.nav_command)
        result.set_result(SimpleNamespace(status=6));EventNode.update_goal(stub)
        stub.zero.assert_called_once()

    def test_referee_reset_stops_and_requires_a_new_explicit_start(self):
        new_core=object()
        stub=SimpleNamespace(start_time=12.,core=object(),core_factory=lambda:new_core,cancel=Mock(),zero=Mock(),
                             core_started=True,finished=True,last_goal_time=5.,goal_key=(1,2,0),nav_command=object(),geofence=False,
                             get_logger=logger,get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=30_000_000_000)))
        stub.reset_mission=lambda:EventNode.reset_mission(stub)
        EventNode.observe(stub,String(data='{"start":false}'))
        stub.zero.assert_called_once();stub.cancel.assert_called_once()
        self.assertIs(stub.core,new_core);self.assertIsNone(stub.start_time);self.assertFalse(stub.finished)
        EventNode.observe(stub,String(data='{"tracks":[]}'))
        self.assertIsNone(stub.start_time)
        EventNode.observe(stub,String(data='{"start":"false"}'))
        self.assertIsNone(stub.start_time)
        EventNode.observe(stub,String(data='{"start":true}'))
        self.assertAlmostEqual(stub.start_time,30.)
        self.assertIs(stub.core,new_core)

    def test_old_map_reply_does_not_authorize_new_fence_mode(self):
        next_reply=Future();sent=[]
        client=SimpleNamespace(service_is_ready=lambda:True,call_async=lambda req:(sent.append(req.map_url) or next_reply))
        stub=SimpleNamespace(geofence=False,map_future=done(SimpleNamespace(result=0)),pending_fence=False,
                             get_logger=logger,map_client=client,get_parameter=lambda name:SimpleNamespace(value='closed.yaml' if name=='geofence_map_file' else 'open.yaml'))
        self.assertFalse(EventNode.load_fence(stub,True))
        self.assertFalse(stub.geofence)
        self.assertFalse(EventNode.load_fence(stub,True))
        self.assertEqual(sent,['closed.yaml'])
        next_reply.set_result(SimpleNamespace(result=0))
        self.assertTrue(EventNode.load_fence(stub,True))

    def test_source_referee_time_keeps_fresh_track_ages_in_the_same_domain(self):
        factory=Mock(return_value=object())
        stub=SimpleNamespace(start_time=None,core_factory=factory,get_logger=logger,
                             get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=30_000_000_000)))
        for stamp in ('future',True,-1,30.2):
            import json
            EventNode.observe(stub,String(data=json.dumps(dict(start=True,referee_start_s=stamp))))
            self.assertIsNone(stub.start_time)
        EventNode.observe(stub,String(data='{"start":true,"referee_start_s":29.98}'))
        self.assertAlmostEqual(stub.start_time,29.98);factory.assert_called_once()
        # A track at source elapsed .02 is current, rather than appearing future.
        self.assertAlmostEqual(30.-stub.start_time-.02,0.)

    def test_cached_mode_does_not_bypass_inflight_opposite_map(self):
        stub=SimpleNamespace(geofence=True,map_future=Future(),pending_fence=False)
        self.assertFalse(EventNode.load_fence(stub,True))

    def test_optical_line_of_sight_ignores_inflation_but_blocks_wall_and_unknown(self):
        from nav_msgs.msg import OccupancyGrid
        grid=OccupancyGrid();grid.header.frame_id='map';grid.info.resolution=.05
        grid.info.width=20;grid.info.height=1;grid.info.origin.orientation.w=1.
        stub=SimpleNamespace(map=grid,map_wall=time.monotonic(),own_size=(.4,.3),input={'tracks':[dict(x=.975,y=.025)]})
        for cost,expected in ((0,True),(99,True),(100,False),(-1,False)):
            data=[0]*20;data[10]=cost;grid.data=data
            self.assertEqual(EventNode.los(stub,(.025,.025,0.),(.975,.025)),expected)

    def test_line_of_sight_ignores_the_targets_own_marked_outline(self):
        # hunter_01 seed 20261201: the LiDAR return on the target's near face
        # marks cell 15 (0.75-0.80 m) although the body starts at 0.775 m.
        from nav_msgs.msg import OccupancyGrid
        grid=OccupancyGrid();grid.header.frame_id='map';grid.info.resolution=.05
        grid.info.width=20;grid.info.height=1;grid.info.origin.orientation.w=1.
        stub=SimpleNamespace(map=grid,map_wall=time.monotonic(),own_size=(.4,.3),input={'tracks':[dict(x=.975,y=.025)]})
        for cell,expected in ((15,True),(13,False)):
            data=[0]*20;data[cell]=100;grid.data=data
            self.assertEqual(EventNode.los(stub,(.025,.025,0.),(.975,.025)),expected)
