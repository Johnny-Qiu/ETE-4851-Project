"""Opt-in ROS interface for the CPU opponent detector.

/perception/camera_detections (std_msgs/String) carries a JSON object with
stamp, camera and detections, including an empty detections list for a miss.
The detections list can be passed to OpponentFusion.update. Range is measured
from the lens and bearing is positive to its left in the horizontal plane.
"""

import json
import math
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .opponent_detector import CameraProjection, YoloOpponentDetector


class OpponentDetectorNode(Node):
    def __init__(self):
        super().__init__('opponent_detector')
        config = self.declare_parameter('config_dir', str(Path.home() / 'ETE-4851-Project/johnny/config')).value
        cameras = self.declare_parameter('cameras', ['front', 'rear']).value
        weights = self.declare_parameter('weights', '').value
        confidence = self.declare_parameter('confidence', 0.25).value
        imgsz = self.declare_parameter('imgsz', 640).value
        self.pixel_sigma = self.declare_parameter('pixel_sigma', 2.0).value
        target_height = self.declare_parameter('target_height_m', 0.0).value
        # Camera mount overrides (2026-12-10, J33 re-tilt): <camera>_pitch_down_deg / <camera>_height_m; the defaults
        # (-99 deg, 0 m) keep johnny/config/camera_geometry.json
        mount = {c: (self.declare_parameter(f'{c}_pitch_down_deg', -99.0).value,
                     self.declare_parameter(f'{c}_height_m', 0.0).value) for c in ('front', 'rear')}
        if not weights:
            raise ValueError('Set the weights parameter to a local Ultralytics checkpoint or NCNN export')
        if not cameras or len(set(cameras)) != len(cameras) or set(cameras) - {'front', 'rear'}:
            raise ValueError('cameras must select front, rear, or both once each')
        if not math.isfinite(self.pixel_sigma) or self.pixel_sigma <= 0:
            raise ValueError('pixel_sigma must be finite and positive')
        if not math.isfinite(target_height) or target_height < 0:
            raise ValueError('target_height_m must be finite and nonnegative (zero uses the box bottom)')
        self.target_height_m = target_height or None
        self.projections = {camera: CameraProjection.from_config(config, camera).with_mount(*mount[camera])
                            for camera in cameras}
        for camera, p in self.projections.items():
            self.get_logger().info(f'{camera} camera: pitch down {p.pitch_down_deg:.1f} deg, height {p.height_m:.3f} m')
        self.detector = YoloOpponentDetector(weights, confidence=confidence, imgsz=imgsz)
        self.publisher = self.create_publisher(String, '/perception/camera_detections', 1)
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for camera in cameras:
            self.create_subscription(Image, f'/camera_wide/{camera}/image_raw', self._callback(camera), image_qos)
        self.get_logger().info(f'CPU opponent detector on {list(cameras)}')

    def _callback(self, camera):
        projection = self.projections[camera]

        def process(msg):
            if (msg.width, msg.height) != (projection.width, projection.height):
                self.get_logger().warning(f'{camera} image size differs from calibration', throttle_duration_sec=5)
                return
            if (msg.encoding not in ('bgr8', 'rgb8') or msg.step < 3 * msg.width
                    or len(msg.data) != msg.height * msg.step):
                self.get_logger().warning(f'{camera} image layout unsupported ({msg.encoding})', throttle_duration_sec=5)
                return
            rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            image = rows[:, :3 * msg.width].reshape(msg.height, msg.width, 3)
            if msg.encoding == 'rgb8':
                image = image[..., ::-1]
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            detections = []
            for box in self.detector.infer(np.ascontiguousarray(image)):
                detection = projection.measure(box, stamp, pixel_sigma=self.pixel_sigma,
                                               target_height_m=self.target_height_m)
                if detection is not None:
                    detections.append(detection)
            payload = dict(stamp=stamp, camera=camera, detections=detections)
            self.publisher.publish(String(data=json.dumps(payload, allow_nan=False)))

        return process


def main():
    rclpy.init()
    node = None
    try:
        node = OpponentDetectorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
