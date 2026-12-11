"""scan_filter_node (2026-12-11): /scan -> /scan_filtered, grass dots removed (robot_perception.scan_filter).

Started by johnny/start_all.sh (skip with NO_SCAN_FILTER=1). Nothing uses /scan_filtered unless asked: the tracker
reads it with game_car.launch.py tracker_scan_topic:=/scan_filtered; base_node's safety stop always stays on /scan.
The dashboard draws the points this node removes in red. Tune live, e.g.:
    ros2 param set /scan_filter min_points 4
    ros2 param set /scan_filter persist false
    ros2 param set /scan_filter enabled false
Heading for the turn compensation comes from /odometry/filtered when the car stack (car.launch.py) runs.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .scan_filter import DEFAULTS, ScanFilter


class ScanFilterNode(Node):
    def __init__(self):
        super().__init__('scan_filter')
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        self.filter = ScanFilter(**{k: self.get_parameter(k).value for k in DEFAULTS})
        self.add_on_set_parameters_callback(self.on_params)
        self.yaw = None
        self.yaw_at = 0.
        self.pub = self.create_publisher(LaserScan, 'scan_filtered', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.sum = dict(scans=0, raw=0, kept=0, flicker=0)
        self.create_timer(5., self.report)
        self.get_logger().info('scan_filter: /scan -> /scan_filtered ' + ', '.join(f'{k}={v}' for k, v in self.filter.p.items()))

    def on_params(self, params):
        try:
            change = {}
            for p in params:
                if p.name not in DEFAULTS:
                    continue
                want = type(DEFAULTS[p.name])
                v = p.value
                if want is float and isinstance(v, int) and not isinstance(v, bool):
                    v = float(v)
                if not isinstance(v, want) or (want is int and isinstance(v, bool)):
                    return SetParametersResult(successful=False, reason=f'{p.name} must be {want.__name__}')
                change[p.name] = v
            self.filter.set(**change)
            if change:
                self.get_logger().info('scan_filter: ' + ', '.join(f'{k}={v}' for k, v in change.items()))
            return SetParametersResult(successful=True)
        except (KeyError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.yaw_at = self.get_clock().now().nanoseconds / 1e9

    def on_scan(self, msg):
        fresh = self.get_clock().now().nanoseconds / 1e9 - self.yaw_at < 0.5
        out, st = self.filter.filter(msg.ranges, msg.angle_increment, msg.range_min, msg.range_max,
                                     self.yaw if fresh else None)
        f = LaserScan()
        f.header = msg.header
        f.angle_min, f.angle_max, f.angle_increment = msg.angle_min, msg.angle_max, msg.angle_increment
        f.time_increment, f.scan_time = msg.time_increment, msg.scan_time
        f.range_min, f.range_max = msg.range_min, msg.range_max
        f.ranges = out
        if len(msg.intensities) == len(out):
            f.intensities = [v if math.isfinite(r) else 0. for v, r in zip(msg.intensities, out)]
        self.pub.publish(f)
        s = self.sum
        s['scans'] += 1; s['raw'] += st['raw']; s['kept'] += st['kept']; s['flicker'] += st['dropped_flicker']

    def report(self):
        s = self.sum
        if s['scans']:
            self.get_logger().info(f"scan_filter: {s['scans']} scans, kept {s['kept'] / max(1, s['raw']):.0%} of "
                                   f"returns, {s['flicker'] / s['scans']:.1f} blinking clumps/scan dropped"
                                   f"{'' if self.filter.p['enabled'] else ' (DISABLED: passthrough)'}")
        else:
            self.get_logger().warning('scan_filter: no /scan in 5 s')
        self.sum = dict(scans=0, raw=0, kept=0, flicker=0)


def main():
    rclpy.init()
    node = ScanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
