"""Replay a johnny/test_logs recording as /wheel/odometry + /imu/data (same maths as robot_hardware base_node),
in real time, and report what the EKF (/odometry/filtered) made of it. For offline EKF checks on the Pi:

    ros2 launch robot_bringup replay.launch.py file:=<csv.gz> t0:=1708 t1:=1722
Prints one JSON line at the end: final EKF pose, wheel-only pose, accumulated yaw of each.
"""
import csv
import gzip
import json
import math
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import Imu

from robot_hardware.drive_model import DriveModel
from robot_hardware.odometry import WheelOdometry, compass_to_yaw, steering_from_pulses


class Replay(Node):
    def __init__(self):
        super().__init__('replay_log')
        any_type = ParameterDescriptor(dynamic_typing=True)  # launch passes 1705 as int, 1705.5 as float
        for name, default in (('file', ''), ('t0', 0.0), ('t1', 1e9), ('config_dir', str(
                Path.home() / 'ETE-4851-Project/johnny/config')), ('imu_yaw_variance', 0.001)):
            self.declare_parameter(name, default, any_type)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        cfg = Path(g('config_dir')).expanduser()
        self.geometry = json.loads((cfg / 'robot_geometry.json').read_text())
        self.setup = json.loads((cfg / 'drive_setup.json').read_text())
        self.model = DriveModel(self.geometry, self.setup)
        self.odom = WheelOdometry(self.geometry['encoder_counts_per_meter'], self.setup['encoder_forward_sign'])
        with gzip.open(Path(g('file')).expanduser(), 'rt') as f:
            self.rows = [r for r in csv.DictReader(f) if float(g('t0')) <= float(r['t']) <= float(g('t1'))]
        self.i = 0
        self.start_wall = None
        self.ekf = None
        self.ekf_yaw_total = 0.0
        self.prev_ekf_yaw = None
        self.wheel_yaw_total = 0.0
        self.imu_total = 0.0
        self.prev_h = None
        self.odom_pub = self.create_publisher(Odometry, 'wheel/odometry', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.create_subscription(Odometry, 'odometry/filtered', self.ekf_cb, 10)
        self.create_timer(0.005, self.tick)
        self.get_logger().info(f'{len(self.rows)} rows from {g("file")}')

    def ekf_cb(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.prev_ekf_yaw is not None:
            self.ekf_yaw_total += math.atan2(math.sin(yaw - self.prev_ekf_yaw), math.cos(yaw - self.prev_ekf_yaw))
        self.prev_ekf_yaw = yaw
        self.ekf = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def tick(self):
        if self.start_wall is None:
            if self.count_subscribers('wheel/odometry') == 0:
                return  # wait for the EKF
            time.sleep(1.0)
            self.start_wall = time.monotonic()
            self.t_first = float(self.rows[0]['t'])
        now = time.monotonic() - self.start_wall
        while self.i < len(self.rows) and float(self.rows[self.i]['t']) - self.t_first <= now:
            self.publish(self.rows[self.i])
            self.i += 1
        if self.i >= len(self.rows) and now > float(self.rows[-1]['t']) - self.t_first + 1.0:
            o = self.odom
            print(json.dumps(dict(rows=len(self.rows), ekf_xy=[round(v, 3) for v in self.ekf] if self.ekf else None,
                                  ekf_yaw_deg=round(math.degrees(self.ekf_yaw_total), 1),
                                  wheel_xy=[round(o.x, 3), round(o.y, 3)],
                                  wheel_yaw_deg=round(math.degrees(self.wheel_yaw_total), 1),
                                  imu_turn_deg=round(-self.imu_total, 1))), flush=True)
            raise SystemExit

    def publish(self, r):
        stamp = self.get_clock().now().to_msg()
        s = steering_from_pulses(int(r['S1']), int(r['S2']), self.setup)
        delta = self.model.delta_from_steering(s) if s is not None else 0.0
        yaw_before = self.odom.yaw
        if self.odom.update(float(r['t']), int(r['E1']), int(r['E2']), delta, self.model):
            d = self.odom.yaw - yaw_before
            self.wheel_yaw_total += math.atan2(math.sin(d), math.cos(d))
            m = Odometry()
            m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, 'odom', 'base_link'
            m.twist.twist.linear.x, m.twist.twist.angular.z = self.odom.v, self.odom.wz
            vv, vw = self.odom.covariances()
            tw = [0.0] * 36
            tw[0], tw[7], tw[14], tw[21], tw[28], tw[35] = vv, 1e-4, 1e-4, 1e-4, 1e-4, vw
            m.twist.covariance = tw
            m.pose.covariance = [1e3 if i % 7 == 0 else 0.0 for i in range(36)]
            self.odom_pub.publish(m)
        if r['VALID'] == '1' and r['ERR'] == '000':
            h = float(r['H'])
            if self.prev_h is not None:
                self.imu_total += (h - self.prev_h + 180) % 360 - 180
            self.prev_h = h
            yaw = compass_to_yaw(h)
            m = Imu()
            m.header.stamp, m.header.frame_id = stamp, 'imu_link'
            m.orientation.z, m.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.orientation_covariance = [1e3, 0.0, 0.0, 0.0, 1e3, 0.0, 0.0, 0.0, float(self.get_parameter('imu_yaw_variance').value)]
            m.angular_velocity_covariance[0] = -1.0
            m.linear_acceleration_covariance[0] = -1.0
            self.imu_pub.publish(m)


def main():
    rclpy.init()
    node = Replay()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
