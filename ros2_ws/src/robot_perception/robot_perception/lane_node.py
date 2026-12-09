"""Event 2 lane detector node: /camera_wide/<cam>/image_raw -> /race/lane (std_msgs/String JSON, INTERFACES.md).

One message per processed frame per camera: {"stamp", "camera", "lateral_offset_m", "heading_err_rad",
"lane_width_m", "confidence", "tape_distance_m"}. race_runner uses the camera that faces the direction of travel.
debug:=true also publishes /race/lane_debug/<cam>/compressed (JPEG overlay, ~5 Hz) for the dashboard / rqt.
"""
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from .lane import CameraModel, LaneDetector


class LaneNode(Node):
    def __init__(self):
        super().__init__('lane_detector')
        self.declare_parameter('config_dir', str(Path.home() / 'ETE-4851-Project/johnny/config'))
        self.declare_parameter('cameras', ['front', 'rear'])
        self.declare_parameter('max_range', 4.0)
        self.declare_parameter('tile_seams', False)
        self.declare_parameter('debug', False)
        cfg = self.get_parameter('config_dir').value
        self.debug = self.get_parameter('debug').value
        self.pub = self.create_publisher(String, 'race/lane', 10)
        self.det, self.dbg_pub, self.dbg_t = {}, {}, {}
        # Keep only the latest image rather than steering from a queued frame.
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for cam in self.get_parameter('cameras').value:
            self.det[cam] = LaneDetector(CameraModel.from_config(cfg, cam),
                                         max_range=self.get_parameter('max_range').value,
                                         tile_seams=self.get_parameter('tile_seams').value)
            self.create_subscription(Image, f'camera_wide/{cam}/image_raw', self.cb(cam), image_qos)
            if self.debug:
                self.dbg_pub[cam] = self.create_publisher(CompressedImage, f'race/lane_debug/{cam}/compressed', 1)
                self.dbg_t[cam] = 0.0
        self.get_logger().info(f'lane detector on {list(self.det)} (debug={self.debug})')

    def cb(self, cam):
        det = self.det[cam]

        def f(msg):
            if msg.encoding not in ('bgr8', 'rgb8', 'mono8'):
                self.get_logger().warning(f'unsupported encoding {msg.encoding}', throttle_duration_sec=5)
                return
            ch = 1 if msg.encoding == 'mono8' else 3
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // ch, ch)[:, :msg.width]
            img = img[..., 0] if ch == 1 else (img[..., ::-1] if msg.encoding == 'rgb8' else img)
            r = det.detect(img)
            r = {'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, 'camera': cam, **r}
            self.pub.publish(String(data=json.dumps(r)))
            if self.debug and time.monotonic() - self.dbg_t[cam] > 0.2:
                self.dbg_t[cam] = time.monotonic()
                ok, jpg = cv2.imencode('.jpg', det.draw(np.ascontiguousarray(img)), [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    m = CompressedImage(header=msg.header, format='jpeg', data=jpg.tobytes())
                    self.dbg_pub[cam].publish(m)
        return f


def main():
    rclpy.init()
    node = LaneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
