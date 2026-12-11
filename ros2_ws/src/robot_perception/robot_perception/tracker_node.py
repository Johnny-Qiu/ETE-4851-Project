"""LiDAR object tracker node: /scan -> /perception/tracks (std_msgs/String JSON) + /perception/predicted_obstacles
(sensor_msgs/PointCloud2, for a Nav2 obstacle layer: where moving tracks will be in 0-1.5 s).

Tracks live in `frame` (default odom; use map once localization publishes map -> odom). Each scan is transformed
with TF at its own stamp, including the upside-down LiDAR roll. JSON: {"stamp": s, "frame": f, "tracks": [...]},
track fields = robot_navigation/events.py Track. `seen` is ROS time in seconds; the event adapter converts it to
seconds since the referee start.
"""
import json
import math
import time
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

from .tracking import ClutterFilter, GroundRing, Tracker, cluster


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
        # max_range 8 m and min_points 3 detect a 0.25-0.4 m car only inside ~8 m; the RPLIDAR C1 reaches 12 m.
        # far_min_points applies to clusters beyond far_range (2026-12-09 ray audit of the CoppeliaSim Hunter runs).
        self.declare_parameter('max_range', 8.0)
        self.declare_parameter('min_points', 3)
        self.declare_parameter('far_min_points', 3)
        self.declare_parameter('far_range', 8.0)
        # Ignore clusters outside the field (0: off). Event fields: 15.24 (event_common.BOUND) in the map frame.
        self.declare_parameter('field_half_m', 0.0)
        self.declare_parameter('field_margin_m', 0.3)
        # Hide ground clutter from /perception/tracks (tracking.ClutterFilter; predicted_obstacles is not filtered).
        self.declare_parameter('clutter_filter', False)
        # Drop grass returns of the tilted scan plane (tracking.GroundRing, J36(c) 2026-12-10; default off).
        self.declare_parameter('ground_cut', False)
        # Extra radius around each known post's outline circle inside which a blob is the post itself (default 0.3).
        # Event 4 drill 12-11: the real post sat ~0.35 m off its map spot, its arms became 'robots in the lane'.
        self.declare_parameter('post_margin', 0.3)
        self.declare_parameter('ground_cut_margin_m', 0.8)
        self.declare_parameter('lidar_height_m', 0.163)
        # Points inside the car's own outline (base_link, m: x_min, x_max, y_min, y_max) are the robot itself:
        # the 2026-12-01 Pi run showed self-hits at (0.07, 0.0) and (-0.07, -0.27).
        self.declare_parameter('self_box', [-0.30, 0.22, -0.20, 0.20])
        self.frame = self.get_parameter('frame').value
        posts = []
        pf = self.get_parameter('posts_file').value
        if pf:
            posts = json.loads(Path(pf).expanduser().read_text())
        field_half = float(self.get_parameter('field_half_m').value)
        if field_half > 0 and self.frame != 'map':
            self.get_logger().warning(f'field_half_m needs the field-centred map frame, not {self.frame}: field gate off')
            field_half = 0.0
        self.tracker = Tracker(posts=posts, field_half_m=field_half,
                               post_margin=float(self.get_parameter('post_margin').value),
                               field_margin_m=float(self.get_parameter('field_margin_m').value))
        self.clutter = ClutterFilter() if self.get_parameter('clutter_filter').value else None
        self.ground = (GroundRing(height_m=float(self.get_parameter('lidar_height_m').value),
                                  margin_m=float(self.get_parameter('ground_cut_margin_m').value))
                       if self.get_parameter('ground_cut').value else None)
        self.ground_log = 0.0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(String, 'perception/tracks', 10)
        self.pred = self.create_publisher(PointCloud2, 'perception/predicted_obstacles', 10)
        self.create_subscription(LaserScan, 'scan', self.scan_cb, qos_profile_sensor_data)
        self.get_logger().info(f'tracking in {self.frame}, {len(posts)} known posts, max_range '
                               f'{self.get_parameter("max_range").value} m, field gate '
                               f'{f"+-{field_half:g} m" if field_half > 0 else "off"}, clutter filter '
                               f'{"on" if self.clutter else "off"}, ground cut {"on" if self.ground else "off"}')

    def scan_cb(self, msg):
        try:
            stamp = Time.from_msg(msg.header.stamp)
            mount = self.tf.lookup_transform('base_link', msg.header.frame_id, Time())  # static
            try:
                pose = self.tf.lookup_transform(self.frame, 'base_link', stamp)
            except TransformException:
                # The EKF's odom -> base_link arrives a few ms after the scan stamp ("extrapolation into the
                # future" on the Pi, 2026-12-01). Use the newest pose if it is recent: <= 0.15 s at 1.67 m/s is
                # a few cm, far below a robot's size.
                pose = self.tf.lookup_transform(self.frame, 'base_link', Time())
                age = (stamp.nanoseconds - Time.from_msg(pose.header.stamp).nanoseconds) * 1e-9
                if abs(age) > 0.15:
                    raise TransformException(f'newest {self.frame} pose is {age:.2f} s from the scan')
        except TransformException as exc:
            self.get_logger().warning(f'no TF {self.frame} <- base_link <- {msg.header.frame_id}: {exc}',
                                      throttle_duration_sec=5.0)
            return
        mt, mq = mount.transform.translation, mount.transform.rotation
        pt, pq = pose.transform.translation, pose.transform.rotation
        mq, pq = (mq.x, mq.y, mq.z, mq.w), (pq.x, pq.y, pq.z, pq.w)
        x0, x1, y0, y1 = self.get_parameter('self_box').value
        max_r = min(self.get_parameter('max_range').value, msg.range_max)
        pts, rs, bear = [], [], []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > max_r:
                continue
            a = msg.angle_min + i * msg.angle_increment
            b = rotate(mq, (r * math.cos(a), r * math.sin(a), 0.0))
            bx, by = b[0] + mt.x, b[1] + mt.y
            if x0 <= bx <= x1 and y0 <= by <= y1:
                continue  # the car itself
            p = rotate(pq, (bx, by, 0.0))
            pts.append((p[0] + pt.x, p[1] + pt.y))
            rs.append(r)
            bear.append(math.atan2(b[1], b[0]))
        if self.ground is not None:
            keep = self.ground.keep(bear, rs)
            pts = [p for p, k in zip(pts, keep) if k]
            rs = [r for r, k in zip(rs, keep) if k]
            tilt = self.ground.tilt_deg()
            now = time.monotonic()
            if tilt and now - self.ground_log > 10.0:
                self.ground_log = now
                self.get_logger().info(f'ground cut: cone {tilt[0]:+.1f} deg down, {tilt[1]:+.1f} nose down, {tilt[2]:+.1f} left down; '
                                       f'dropped {len(keep) - sum(keep)}/{len(keep)} returns')
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        tracks = self.tracker.update(t, cluster(
            pts, rs, msg.angle_increment, min_points=self.get_parameter('min_points').value,
            far_min_points=self.get_parameter('far_min_points').value, far_range=self.get_parameter('far_range').value))
        if self.clutter is not None:
            tracks = self.clutter.filter(t, tracks)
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
