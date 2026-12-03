"""Explicit-start Event 2 ROS adapter; steady safety timer in either clock mode."""
import json
import os
import signal
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robot_description.camera_geometry import load_cameras
from robot_description.geometry import load_geometry
from .race import Race


class RaceNode(Node):
    def __init__(self, **kwargs):
        super().__init__('race_runner', **kwargs)
        for name, value in [('geometry_file', ''), ('camera_geometry_file', ''), ('camera_mounts_file', ''),
                            ('course_length_m', 0.), ('surface', 'pavement'), ('start_edge_gap_m', 0.), ('speed_fraction', 1.),
                            ('target_overshoot_m', .2), ('tape_width_m', .05), ('tape_distance_bias_m', .05),
                            ('race_timeout_s', 120.)]:
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        self.core = Race(load_geometry(p('geometry_file')), load_cameras(p('camera_geometry_file'), p('camera_mounts_file'), p('geometry_file')),
                         p('course_length_m'), p('surface'), p('start_edge_gap_m'), p('speed_fraction'),
                         p('target_overshoot_m'), p('tape_width_m'), p('tape_distance_bias_m'), p('race_timeout_s'))
        self.command = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.mode = self.create_publisher(String, '/drive/steer_mode', 10)
        self.status = self.create_publisher(String, '/race/status', 10)
        self.create_subscription(String, '/race/lane', self.lane, 10)
        self.create_subscription(Odometry, '/wheel/odometry', self.wheel, qos_profile_sensor_data)
        self.create_service(Trigger, '/race/start', self.start)
        self.create_service(Trigger, '/race/reset', self.reset)
        self.shutdown_requested = False
        self.create_timer(.04, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now(self): return self.get_clock().now().nanoseconds*1e-9

    def lane(self, msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict): self.core.lane_input(value, self.now(), time.monotonic())
        except (ValueError, TypeError, KeyError): pass

    def wheel(self, msg):
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if -.05 <= self.now()-stamp <= .2:
            self.core.wheel_input(stamp, msg.twist.twist.linear.x, msg.twist.twist.angular.z, time.monotonic())

    def start(self, request, response):
        response.success, response.message = self.core.start(self.now(), time.monotonic())
        return response

    def reset(self, request, response):
        # Zero first. Reset invalidates feedback, tape and start authority.
        self.zero(); self.core.reset()
        response.success = True; response.message = 'reset; restage and explicitly start'
        return response

    def publish(self, vx, wz, mode):
        self.mode.publish(String(data=mode))  # 25 Hz > real-car >=1 Hz refresh.
        msg = TwistStamped(); msg.header.frame_id = 'base_link'; msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(vx); msg.twist.angular.z = float(wz)
        self.command.publish(msg)

    def zero(self): self.publish(0., 0., '4ws')

    def tick(self):
        now = self.now(); command = self.core.tick(now, time.monotonic())
        self.publish(command.vx, command.wz, command.mode)
        self.status.publish(String(data=json.dumps(dict(state=command.state, mode=command.mode, reason=command.reason,
            elapsed_s=None if self.core.started is None else now-self.core.started, finish_s=self.core.finish_s,
            estimated_s_m=self.core.position(now), front_tape_m=self.core.distance('front', now),
            rear_tape_m=self.core.distance('rear', now), turn_crossed=self.core.turn_crossed,
            rejected_tapes=self.core.rejected_tapes, use_sim_time=self.get_parameter('use_sim_time').value))))


def main():
    if os.environ.get('ROS_DISTRO') != 'lyrical': raise RuntimeError('ROS Lyrical required')
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RaceNode()
    for sig in (signal.SIGINT, signal.SIGTERM): signal.signal(sig, lambda *_: setattr(node, 'shutdown_requested', True))
    try:
        while rclpy.ok() and not node.shutdown_requested: rclpy.spin_once(node, timeout_sec=.04)
    finally:
        if rclpy.ok(): node.zero()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
