"""scan_filter_node (2026-12-11): /scan -> /scan_filtered, grass dots removed (robot_perception.scan_filter).

Started by johnny/start_all.sh (skip with NO_SCAN_FILTER=1). Nothing uses /scan_filtered unless asked: the tracker
reads it with game_car.launch.py tracker_scan_topic:=/scan_filtered; base_node's safety stop always stays on /scan.
The dashboard draws the points this node removes in red. Tune live, e.g.:
    ros2 param set /scan_filter min_points 4
    ros2 param set /scan_filter persist false
    ros2 param set /scan_filter enabled false
Heading for the turn compensation comes from /odometry/filtered when the car stack (car.launch.py) runs.
Ground ring cut: bearings from the TF base_link <- laser (re-read every 2 s: the dashboard Yaw buttons change it);
car roll/pitch from /imu/tilt (geometry_msgs/Vector3Stamped, x = roll deg, y = pitch deg as the board reports
them; published by base_node and by the drive dashboard, whichever owns the serial port).
/scan_filter/status (std_msgs/String JSON, 2 Hz): ring fit and IMU numbers, for the lift test and tuning.
"""
import json
import math

import rclpy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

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
        self.create_subscription(Vector3Stamped, '/imu/tilt', self.on_tilt, 10)
        self.status_pub = self.create_publisher(String, 'scan_filter/status', 10)
        self.tilt, self.tilt_at = None, 0.
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.mount = None            # (frame, R00, R01, R10, R11) of base_link <- laser
        self.mount_at = -9.
        self.bear_key, self.bearings = None, None
        self.status_at = 0.
        self.sum = dict(scans=0, raw=0, kept=0, flicker=0, ground=0)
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

    def on_tilt(self, msg):
        self.tilt = (msg.vector.x, msg.vector.y)
        self.tilt_at = self.get_clock().now().nanoseconds / 1e9

    def bearings_for(self, msg, now):
        """Bearing (rad, base_link) of every beam, from the static TF; None until the TF is there."""
        if now - self.mount_at > 2.0:
            self.mount_at = now
            try:
                q = self.tf.lookup_transform('base_link', msg.header.frame_id, rclpy.time.Time()).transform.rotation
                x, y, z, w = q.x, q.y, q.z, q.w
                m = (msg.header.frame_id, 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z))
                if m != self.mount:
                    self.mount, self.bear_key = m, None
            except Exception:  # TF not there yet: no ground cut this scan
                pass
        if self.mount is None or self.mount[0] != msg.header.frame_id:
            return None
        key = (self.mount, len(msg.ranges), msg.angle_min, msg.angle_increment)
        if key != self.bear_key:
            _, r00, r01, r10, r11 = self.mount
            self.bearings = [math.atan2(r10 * math.cos(a) + r11 * math.sin(a), r00 * math.cos(a) + r01 * math.sin(a))
                             for a in (msg.angle_min + i * msg.angle_increment for i in range(len(msg.ranges)))]
            self.bear_key = key
        return self.bearings

    def on_scan(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        fresh = now - self.yaw_at < 0.5
        tilt = self.tilt if now - self.tilt_at < 0.5 else None
        out, st = self.filter.filter(msg.ranges, msg.angle_increment, msg.range_min, msg.range_max,
                                     self.yaw if fresh else None, self.bearings_for(msg, now), tilt)
        if now - self.status_at >= 0.5:
            self.status_at = now
            fit = self.filter.last_fit
            self.status_pub.publish(String(data=json.dumps(dict(
                ring_deg=self.filter.ring_deg(),
                fit_deg=None if fit is None else [round(math.degrees(v), 2) for v in fit],
                imu_roll_pitch_deg=tilt, ground_removed=st['ground_removed'], flicker_dropped=st['dropped_flicker'],
                kept=st['kept'], raw=st['raw'], tf=self.mount is not None))))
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
        s['scans'] += 1; s['raw'] += st['raw']; s['kept'] += st['kept']; s['flicker'] += st['dropped_flicker']; s['ground'] += st['ground_removed']

    def report(self):
        s = self.sum
        if s['scans']:
            self.get_logger().info(f"scan_filter: {s['scans']} scans, kept {s['kept'] / max(1, s['raw']):.0%} of "
                                   f"returns, {s['flicker'] / s['scans']:.1f} blinking clumps/scan dropped, {s['ground'] / s['scans']:.0f} ground "
                                   f"returns/scan cut, ring {self.filter.ring_deg()}, imu {self.tilt}"
                                   f"{'' if self.filter.p['enabled'] else ' (DISABLED: passthrough)'}")
        else:
            self.get_logger().warning('scan_filter: no /scan in 5 s')
        self.sum = dict(scans=0, raw=0, kept=0, flicker=0, ground=0)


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
