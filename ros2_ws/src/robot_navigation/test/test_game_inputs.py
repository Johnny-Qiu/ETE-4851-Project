import math
import unittest
from robot_navigation.events import Track
from robot_navigation.game_inputs import tracker_tracks


class GameInputs(unittest.TestCase):
    def test_converts_absolute_time_and_rotates_pose_and_velocity(self):
        track=dict(id='robot',x=2.,y=1.,vx=1.,vy=0.,seen=103.2,yaw=.1,length=.4,width=.3)
        converted=tracker_tracks({'tracks':[track]},100.,(10.,-2.,math.pi/2))[0]
        self.assertAlmostEqual(converted['x'],9.)
        self.assertAlmostEqual(converted['y'],0.)
        self.assertAlmostEqual(converted['vx'],0.)
        self.assertAlmostEqual(converted['vy'],1.)
        self.assertAlmostEqual(converted['seen'],3.2)
        self.assertAlmostEqual(converted['yaw'],math.pi/2+.1)
        self.assertEqual(Track(**converted).id,'robot')
        self.assertEqual(track['seen'],103.2)

    def test_rejects_invalid_tracks_and_accepts_empty_scan(self):
        self.assertEqual(tracker_tracks({'tracks':[]},100.),[])
        for value in (float('nan'),float('inf')):
            with self.assertRaises(ValueError):tracker_tracks({'tracks':[dict(id='bad',x=value,y=0.)]},0.)
