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
    def test_drains_every_frame_in_order_and_keeps_batch_clock(self):
        frames=[];clocks=[];contacts=[];pending=queue.Queue()
        pending.put(dict(time=.08,collision_steps=0,last_collision_time=-1,frames=[dict(time=0.,state='first'),dict(time=.04,state='second')]))
        pending.put(dict(time=.12,collision_steps=7,last_collision_time=.1,frames=[dict(time=.08,state='third')]))
        stub=SimpleNamespace(worker_error=None,batches=pending,
                             pubs={'clock':SimpleNamespace(publish=clocks.append),'contacts':SimpleNamespace(publish=contacts.append)},publish_frame=frames.append)
        Bridge.publish_pending(stub)
        self.assertEqual([f['state'] for f in frames],['first','second','third'])
        self.assertEqual([m.clock.nanosec for m in clocks],[80000000,120000000])
        import json
        self.assertEqual(json.loads(contacts[-1].data)['collision_steps'],7)
        self.assertTrue(pending.empty())

    def test_worker_failure_reaches_executor(self):
        failure=RuntimeError('sensor queue overflow')
        with self.assertRaises(RuntimeError) as caught:
            Bridge.publish_pending(SimpleNamespace(worker_error=failure))
        self.assertIs(caught.exception.__cause__,failure)
