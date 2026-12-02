"""Independent referee: beep requests alone cannot award a hit or trade."""
import json
from pathlib import Path
from types import SimpleNamespace
import time
import unittest

from robot_navigation.events import TradingPost,Track
try:
    from robot_navigation.sim_game_inputs import SimulationGameInputs
    from std_msgs.msg import String
except ImportError:
    SimulationGameInputs=None

ROOT=Path(__file__).resolve().parents[4]


@unittest.skipIf(SimulationGameInputs is None,'requires Lyrical ROS dependencies')
class SimulationReferee(unittest.TestCase):
    def trader(self):
        post=json.loads((ROOT/'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())[0]
        nx,ny=post['outward'];ox,oy=post['opening']
        stub=SimpleNamespace(ref_start=100.,pose=(ox+nx*.01,oy+ny*.01,post['yaw']),pose_wall=time.monotonic(),
                             now=lambda:110.,role='trader',posts=[post],trade_rule=TradingPost((0,0),[post]),
                             contacts=0,beep_records=[],pending=[],visited=set(),hit=False)
        return stub,post

    def test_trade_requires_complete_beep_and_wheels_inside_throughout(self):
        stub,post=self.trader();SimulationGameInputs.beep(stub,String(data='{"duration_s":0.5}'))
        self.assertFalse(stub.visited)
        SimulationGameInputs.resolve_beeps(stub,110.2);self.assertFalse(stub.visited)
        original=stub.pose;stub.pose=tuple(post['staging'])
        SimulationGameInputs.resolve_beeps(stub,110.3);stub.pose=original
        SimulationGameInputs.resolve_beeps(stub,110.6)
        self.assertFalse(stub.visited);self.assertFalse(stub.beep_records[0]['valid'])
        self.assertTrue(stub.beep_records[0]['completed'])

    def test_trade_rejects_contact_but_scores_completed_clear_beep(self):
        for collision in (False,True):
            stub,post=self.trader();SimulationGameInputs.beep(stub,String(data='{"duration_s":0.5}'))
            stub.contacts=int(collision);SimulationGameInputs.resolve_beeps(stub,110.6)
            self.assertEqual(stub.visited,set() if collision else {post['id']})

    def test_shot_needs_rule_range_and_full_duration(self):
        for distance,duration,valid in [(1.,.5,False),(.8,.49,False),(.8,.5,True)]:
            stub=SimpleNamespace(ref_start=100.,pose=(0.,0.,0.),pose_wall=time.monotonic(),now=lambda:110.,role='hunter',
                                 own_size=(.4,.3),posts=[],occluders=[],opponent=lambda:Track('opponent',distance,0.,length=.4,width=.25),
                                 beep_records=[],pending=[],hit=False)
            SimulationGameInputs.beep(stub,String(data=json.dumps(dict(duration_s=duration))))
            self.assertFalse(stub.hit)
            SimulationGameInputs.resolve_beeps(stub,110.6)
            self.assertEqual(stub.hit,valid)

    def test_stale_pose_cannot_award_trade(self):
        stub,_=self.trader();stub.pose_wall-=1.
        SimulationGameInputs.beep(stub,String(data='{"duration_s":0.5}'))
        self.assertFalse(stub.pending)
