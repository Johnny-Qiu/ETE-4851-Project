"""ROS-runtime regression: catch-up batches retain every sensor observation."""
import queue
from types import SimpleNamespace
import unittest

try:
    from robot_navigation.bridge import Bridge
except ImportError:
    Bridge=None


@unittest.skipIf(Bridge is None,'requires the Lyrical ROS bridge dependencies')
class BridgeStream(unittest.TestCase):
    def test_only_supported_steering_modes_change_the_plant_mode(self):
        from std_msgs.msg import String
        stub=SimpleNamespace(steer_mode='4ws',get_logger=lambda:SimpleNamespace(warning=lambda message:None))
        for mode in ('front','rear','4ws'):
            Bridge.steering_mode(stub,String(data=mode));self.assertEqual(stub.steer_mode,mode)
        Bridge.steering_mode(stub,String(data='crab'));self.assertEqual(stub.steer_mode,'4ws')

    def test_drains_every_frame_in_order_and_keeps_contact_counts(self):
        frames=[];contacts=[];pending=queue.Queue()
        pending.put(dict(time=.08,collision_steps=0,last_collision_time=-1,frames=[dict(time=0.,state='first'),dict(time=.04,state='second')]))
        pending.put(dict(time=.12,collision_steps=7,last_collision_time=.1,frames=[dict(time=.08,state='third')]))
        stub=SimpleNamespace(worker_error=None,batches=pending,
                             pubs={'contacts':SimpleNamespace(publish=contacts.append)},publish_frame=frames.append)
        Bridge.publish_pending(stub)
        self.assertEqual([f['state'] for f in frames],['first','second','third'])
        import json
        self.assertEqual(json.loads(contacts[-1].data)['collision_steps'],7)
        self.assertEqual(json.loads(contacts[-1].data)['time'],.12)
        self.assertTrue(pending.empty())

    def test_worker_failure_reaches_executor(self):
        failure=RuntimeError('sensor queue overflow')
        with self.assertRaises(RuntimeError) as caught:
            Bridge.publish_pending(SimpleNamespace(worker_error=failure))
        self.assertIs(caught.exception.__cause__,failure)
