"""Offline checks for detector inference, range and the fusion-facing contract."""

import json
import math
import sys
import time
import unittest
from array import array
from importlib.util import find_spec
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_perception.fusion import OpponentFusion  # noqa: E402
from robot_perception.opponent_detector import CameraProjection, RobotBox, YoloOpponentDetector  # noqa: E402


class OpponentDetectorTest(unittest.TestCase):
    def setUp(self):
        self.camera = CameraProjection(640, 360, 400., 500., 180., 0.2, 0.17, 0.)

    def test_calibrated_ground_range_and_left_bearing_accept_fusion(self):
        box = RobotBox((220., 185., 260., 205.), 'shell', 0.8)
        det = self.camera.measure(box, 4.2)
        self.assertEqual(det['t'], 4.2)
        self.assertEqual(det['label'], 'shell')
        self.assertEqual(det['confidence'], 0.8)
        self.assertAlmostEqual(det['bearing'], math.atan2(0.8, 4.0))
        self.assertAlmostEqual(det['range_m'], math.hypot(4.0, 0.8))
        self.assertGreater(det['sigma_b'], 0.)
        self.assertGreater(det['sigma_r'], 0.)
        output = OpponentFusion().update(4.2, (0., 0., 0.), [], [json.loads(json.dumps(det))])
        self.assertEqual(output['source'], 'camera')
        self.assertAlmostEqual(output['x'], 4.17)
        self.assertAlmostEqual(output['y'], 0.8)

    def test_rear_calibration_uses_j19_intrinsics_and_applies_to_fusion(self):
        config = Path(__file__).resolve().parents[4] / 'johnny' / 'config'
        rear = CameraProjection.from_config(config, 'rear')
        # Inverse projection of a ground point 2 m behind and 0.4 m to the right of the car,
        # expressed in the rear-looking camera's forward and left axes.
        fwd, left = 2., 0.4
        pitch = math.atan2(rear.height / 2 - rear.horizon_row, rear.fy)
        cp, sp = math.cos(pitch), math.sin(pitch)
        depth = fwd * cp + rear.height_m * sp
        u = rear.width / 2 - rear.fx * left / depth
        v = rear.height / 2 + rear.fy * (rear.height_m * cp - fwd * sp) / depth
        det = rear.measure(RobotBox((u - 10, v - 10, u + 10, v), 'case', 0.8), 4.2)
        x, y = OpponentFusion().camera_point((0., 0., 0.), det)[0]
        angle = rear.cam_yaw - math.pi
        self.assertAlmostEqual(x, rear.lens_x - fwd * math.cos(angle) + left * math.sin(angle))
        self.assertAlmostEqual(y, -fwd * math.sin(angle) - left * math.cos(angle))

    def test_target_height_uses_top_even_when_base_is_hidden(self):
        # A 0.30 m top 5 m away is 10 px above the level horizon.
        box = RobotBox((310., 170., 330., 178.), 'case', 0.8)
        self.assertIsNone(self.camera.measure(box, 4.2))
        det = self.camera.measure(box, 4.2, target_height_m=0.30)
        self.assertEqual(det['range_method'], 'target_height')
        self.assertAlmostEqual(det['bearing'], 0.)
        self.assertAlmostEqual(det['range_m'], 5.)

    def test_range_sigma_grows_with_distance_and_crossing_horizon_rejects(self):
        def at_row(row):
            return self.camera.measure(RobotBox((310., row - 8, 330., row), 'case', 0.8), 4.2)

        self.assertGreater(at_row(190.)['sigma_r'], 4 * at_row(205.)['sigma_r'])
        self.assertIsNone(at_row(181.))
        self.assertIsNone(at_row(360.))
        self.assertIsNone(self.camera.measure(RobotBox((0., 175., 30., 200.), 'case', 0.8), 4.2))

    def test_inference_uses_cpu_and_keeps_raw_boxes(self):
        tensor = lambda values: SimpleNamespace(tolist=lambda: values)  # noqa: E731
        boxes = SimpleNamespace(xyxy=tensor([[11., 22., 33., 44.]]),
                                cls=tensor([2.]), conf=tensor([0.83]))
        model = Mock()
        model.predict.return_value = [SimpleNamespace(boxes=boxes, names={2: 'home_depot'})]
        load = Mock(return_value=model)
        frame = object()
        with patch.dict(sys.modules, ultralytics=SimpleNamespace(YOLO=load)):
            weights = Path(__file__)
            detector = YoloOpponentDetector(weights, confidence=0.4, imgsz=320)
            self.assertEqual(detector.infer(frame), (RobotBox((11., 22., 33., 44.), 'home_depot', 0.83),))
            load.assert_called_once_with(str(weights.resolve()), task='detect')
            model.predict.assert_called_once_with(frame, device='cpu', conf=0.4, imgsz=320, verbose=False)


@unittest.skipUnless(find_spec('rclpy'), 'ROS 2 is needed for the publisher integration test')
class OpponentDetectorNodeTest(unittest.TestCase):
    def test_padded_rgb_capture_stamp_and_empty_detection_message(self):
        import rclpy
        from sensor_msgs.msg import Image
        from std_msgs.msg import String

        from robot_perception.opponent_detector_node import OpponentDetectorNode

        config = Path(__file__).resolve().parents[4] / 'johnny' / 'config'
        model = Mock()
        model.predict.return_value = [SimpleNamespace(boxes=None)]
        with patch.dict(sys.modules, ultralytics=SimpleNamespace(YOLO=Mock(return_value=model))):
            weights = Path(__file__).resolve()
            args = ['--ros-args', '-p', f'weights:={weights}', '-p', f'config_dir:={config}', '-p', 'cameras:=[front]']
            rclpy.init(args=args)
            self.addCleanup(rclpy.try_shutdown)
            detector = OpponentDetectorNode()
            self.addCleanup(detector.destroy_node)
            subscriber = rclpy.create_node('opponent_detector_test_subscriber', use_global_arguments=False)
            self.addCleanup(subscriber.destroy_node)
            received = []
            subscriber.create_subscription(String, '/perception/camera_detections',
                                           lambda msg: received.append(json.loads(msg.data)), 1)
            deadline = time.monotonic() + 5.0
            while detector.publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(subscriber, timeout_sec=0.05)
            self.assertGreater(detector.publisher.get_subscription_count(), 0)

            width, height = detector.projections['front'].width, detector.projections['front'].height
            row = bytes([7, 13, 17]) * width + bytes([99])
            image = Image(width=width, height=height, encoding='rgb8', step=len(row), data=array('B', row * height))
            image.header.stamp.sec = 12
            image.header.stamp.nanosec = 345000000
            detector._callback('front')(image)
            deadline = time.monotonic() + 5.0
            while not received and time.monotonic() < deadline:
                rclpy.spin_once(subscriber, timeout_sec=0.05)
            self.assertEqual(received, [dict(stamp=12.345, camera='front', detections=[])])
            bgr = model.predict.call_args.args[0]
            self.assertEqual(bgr.shape, (height, width, 3))
            self.assertEqual(bgr[0, 0].tolist(), [17, 13, 7])
            self.assertEqual(bgr[-1, -1].tolist(), [17, 13, 7])


if __name__ == '__main__':
    unittest.main()


def test_with_mount_re_tilts_and_re_heights_the_camera():
    """J33 re-tilt (2026-12-10): pitch / height are parameters; ranges follow the new mount."""
    import math as _m
    from robot_perception.opponent_detector import CameraProjection
    p = CameraProjection(640, 480, 500., 500., 240., .25, -.2, _m.pi)
    assert abs(p.pitch_down_deg) < 1e-9
    q = p.with_mount(pitch_down_deg=20., height_m=.30)
    assert abs(q.pitch_down_deg - 20.) < 1e-9 and q.height_m == .30
    assert p.with_mount() is p and p.with_mount(-99., 0.) is p and p.with_mount(float('nan'), -1.) is p
    # a pixel row on the ground: tilting further down makes the same row nearer
    near = q._polar(320, 400, 0.)[1]
    far = p.with_mount(height_m=.30)._polar(320, 400, 0.)[1]
    assert near < far
