"""LiDAR object tracker node: /scan -> /perception/tracks (std_msgs/String JSON) + /perception/predicted_obstacles
(sensor_msgs/PointCloud2, for a Nav2 obstacle layer: where moving tracks will be in 0-1.5 s).

Tracks live in `frame` (default odom; use map once localization publishes map -> odom). Each scan is transformed
with TF at its own stamp, including the upside-down LiDAR roll. JSON: {"stamp": s, "frame": f, "tracks": [...]},
track fields = robot_navigation/events.py Track. `seen` is ROS time in seconds; the event adapter converts it to
seconds since the referee start.
"""
import json
import math
from pathlib import Path

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .tracking import Tracker, cluster


def rotate(q, v):
    """Rotate vector v by quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx)


class TrackerNode(Node):
    def __init__(self):
        super().__init__('lidar_tracker')
        self.declare_parameter('frame', 'odom')
        self.declare_parameter('posts_file', '')
        self.declare_parameter('max_range', 8.0)
        self.frame = self.get_parameter('frame').value
        posts = []
        pf = self.get_parameter('posts_file').value
        if pf:
            posts = json.loads(Path(pf).expanduser().read_text())
        self.tracker = Tracker(posts=posts)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(String, 'perception/tracks', 10)
        self.pred = self.create_publisher(PointCloud2, 'perception/predicted_obstacles', 10)
        self.create_subscription(LaserScan, 'scan', self.scan_cb, qos_profile_sensor_data)
        self.get_logger().info(f'tracking in {self.frame}, {len(posts)} known posts')

    def scan_cb(self, msg):
        try:
            tf = self.tf.lookup_transform(self.frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                                          Duration(seconds=0.1))
        except TransformException as exc:
            self.get_logger().warn(f'no TF {self.frame} <- {msg.header.frame_id}: {exc}', throttle_duration_sec=5.0)
            return
        tr, ro = tf.transform.translation, tf.transform.rotation
        q = (ro.x, ro.y, ro.z, ro.w)
        max_r = min(self.get_parameter('max_range').value, msg.range_max)
        pts, rs = [], []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > max_r:
                continue
            a = msg.angle_min + i * msg.angle_increment
            p = rotate(q, (r * math.cos(a), r * math.sin(a), 0.0))
            pts.append((p[0] + tr.x, p[1] + tr.y))
            rs.append(r)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        tracks = self.tracker.update(t, cluster(pts, rs, msg.angle_increment))
        self.pub.publish(String(data=json.dumps(dict(stamp=t, frame=self.frame, tracks=tracks))))
        header = msg.header
        header.frame_id = self.frame
        self.pred.publish(point_cloud2.create_cloud_xyz32(
            header, [(x, y, 0.1) for x, y in self.tracker.predicted_points()]))


def main():
    rclpy.init()
    node = TrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
