"""Explicit-start Event 2 ROS adapter; steady safety timer in either clock mode."""
import json
import math
import os
import signal
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robot_description.camera_geometry import load_cameras
from robot_description.geometry import load_geometry
from .race import Race
from .heading_race import HeadingRace
from . import lane_filter as lane_filter_module
from .lane_race import LaneRace, drive_ready


class RaceNode(Node):
    def __init__(self, **kwargs):
        super().__init__('race_runner', **kwargs)
        for name, value in [('geometry_file', ''), ('camera_geometry_file', ''), ('camera_mounts_file', ''),
                            ('course_length_m', 0.), ('surface', 'pavement'), ('start_edge_gap_m', 0.), ('speed_fraction', 1.),
                            ('target_overshoot_m', .2), ('tape_width_m', .05), ('tape_distance_bias_m', .05),
                            ('race_timeout_s', 120.), ('heading_fallback', False),
                            ('use_confirmed_tape', False), ('finish_odom_extension_m', 0.),
                            ('filter_rear_lane_jumps', False), ('lane_filter', False),
                            ('race_steer_mode', '4ws'), ('lane_rear_uphill', True),
                            ('lane_lookahead_per_mps', lane_filter_module.LOOKAHEAD_PER_MPS)]:
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        self.lane_filter = p('lane_filter')
        # Lane steering lead point L = this * |v| (1.4 default; 1.7 if the car weaves in daylight: C5 sim, more
        # margin for loop delay, ~0.05 m more full-speed pull offset). Module-wide, read on every steering step.
        lane_filter_module.LOOKAHEAD_PER_MPS = float(p('lane_lookahead_per_mps'))
        # Lane-filter mode runs HeadingRace's race logic (distance, turnaround, finish) with lane steering.
        self.heading_fallback = p('heading_fallback') or self.lane_filter
        core_type = LaneRace if self.lane_filter else HeadingRace if self.heading_fallback else Race
        options = {}
        if self.heading_fallback:
            options = dict(use_confirmed_tape=p('use_confirmed_tape'),
                           finish_odom_extension_m=p('finish_odom_extension_m'),
                           filter_rear_lane_jumps=p('filter_rear_lane_jumps'))
        self.core = core_type(
            load_geometry(p('geometry_file')),
            load_cameras(p('camera_geometry_file'), p('camera_mounts_file'), p('geometry_file')),
            p('course_length_m'), p('surface'), p('start_edge_gap_m'), p('speed_fraction'),
            p('target_overshoot_m'), p('tape_width_m'), p('tape_distance_bias_m'), p('race_timeout_s'),
            **options)
        # race_steer_mode single = front axle uphill, rear axle on the return (HeadingRace.single_axle).
        if p('race_steer_mode') not in ('4ws', 'single'):
            raise ValueError("race_steer_mode must be '4ws' or 'single'")
        self.core.single_axle = p('race_steer_mode') == 'single'
        self.drive_modes = ('4ws', 'front', 'rear') if self.core.single_axle else ('4ws',)
        self.core.lane_rear_uphill = bool(p('lane_rear_uphill'))
        self.drive_state = None
        self.drive_seen = -math.inf
        if self.heading_fallback:
            # Base publishes this IMU stream reliably with each usable heading.
            self.create_subscription(Imu, '/imu/data', self.imu, qos_profile_sensor_data)
            self.create_subscription(String, '/drive/status', self.drive_status, 10)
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

    def imu(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        q = msg.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if -.05 <= self.now() - stamp <= .2 and .9 <= norm <= 1.1 and msg.orientation_covariance[0] >= 0:
            if self.lane_filter:
                # FW10 relative heading as ROS CCW yaw (base_node publishes a yaw-only quaternion).
                self.core.imu_input(stamp, time.monotonic(), 2 * math.atan2(q.z, q.w))
            else:
                self.core.imu_input(stamp, time.monotonic())

    def drive_status(self, msg):
        try:
            state = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(state, dict):
            self.drive_state = state
            self.drive_seen = time.monotonic()

    def heading_drive_ready(self, wall):
        return wall - self.drive_seen <= 1.0 and drive_ready(self.drive_state, self.lane_filter, self.drive_modes)

    def start(self, request, response):
        if self.heading_fallback and not self.heading_drive_ready(time.monotonic()):
            response.success = False
            response.message = ('armed FW9 4WS with base heading hold OFF required (lane_filter)' if self.lane_filter
                                else 'armed FW9 with blended 4WS heading hold required')
            return response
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
        now, wall = self.now(), time.monotonic()
        if (self.heading_fallback and self.core.state not in ('IDLE', 'DONE', 'FAULT')
                and not self.heading_drive_ready(wall)):
            self.core.state = 'FAULT'
            self.core.last_reason = 'drive disarmed or heading hold unavailable'
        command = self.core.tick(now, wall)
        self.publish(command.vx, command.wz, command.mode)
        lane = dict(lane_filter=True, **self.core.lane_status()) if self.lane_filter else {}
        self.status.publish(String(data=json.dumps(dict(state=command.state, mode=command.mode, reason=command.reason,
            elapsed_s=None if self.core.started is None else now-self.core.started, finish_s=self.core.finish_s,
            estimated_s_m=self.core.position(now), front_tape_m=self.core.distance('front', now),
            rear_tape_m=self.core.distance('rear', now), turn_crossed=self.core.turn_crossed,
            heading_fallback=self.heading_fallback,
            rejected_tapes=self.core.rejected_tapes, use_sim_time=self.get_parameter('use_sim_time').value, **lane))))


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
