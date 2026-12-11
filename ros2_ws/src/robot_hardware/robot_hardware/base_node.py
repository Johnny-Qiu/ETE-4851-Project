"""Real-car base node: the only owner of the Nucleo serial port while ROS drives the car.

/cmd_vel (TwistStamped)  -> measured throttle map + 0.3 s ramp, steering from yaw rate (opposite-phase 4WS),
                            LiDAR safety limit, optional heading hold -> FW9 protocol v5 frames at 25 Hz
telemetry (25 Hz)        -> /wheel/odometry, /imu/data (FW9 NDOF heading, see INTERFACES.md), /drive/status
/drive/enable (SetBool)  -> arm (true) / disarm (false). Never arms by itself.
/drive/steer_mode (String) -> '4ws' (default) | 'front' | 'rear' (Event 2): steer one axle, other centred.
                            Back to '4ws' on disarm and restart. Publish it with every mode change (reliable).
allow_crab (param, default false): /cmd_vel linear.y != 0 in '4ws' steers the axles separately (DriveModel.axle_angles):
                            wz = 0 is crab (same phase, heading kept, travel up to the 15.8 deg lock off the heading).
                            Off: linear.y is ignored as before. Odometry then publishes vy; the reflex checks along
                            the travel direction.

Safety: no fresh /cmd_vel for 0.5 s -> zero throttle (stays armed, MCU coast-down); MCU disarms on its own
250 ms command timeout if this node stops sending; telemetry stale 0.5 s or board fault -> disarm.
Do not run the drive dashboard at the same time (both need the serial port).
"""
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .drive_model import CRAB_REAR_SCALES, DriveModel, crab_locks_deg, ramp_fraction, stage_axles
from .heading_hold import HeadingHold
from .odometry import HeadingJumpFilter, WheelOdometry, axle_values_from_pulses, compass_to_yaw, steering_from_pulses
from .protocol import Control, servo_mode
from .safety import SafetyReflex

CMD_TIMEOUT = 0.5
TELEMETRY_TIMEOUT = 0.5


def load_mount(config_dir):
    """Same rules as johnny/lidar_mount.py (yaw null -> ~/robot_nav_calibration.json laser_yaw_rad, else 0)."""
    m = json.loads((config_dir / 'lidar_mount.json').read_text())
    yaw = m.get('yaw_rad')
    if yaw is None:
        try:
            cal = json.loads((Path.home() / 'robot_nav_calibration.json').read_text())
            yaw = float(cal['laser_yaw_rad']) if cal.get('laser_frame', m['frame']) == m['frame'] else 0.
        except (OSError, ValueError, KeyError):
            yaw = 0.
    return dict(frame=m['frame'], x=float(m['x_m']), y=float(m['y_m']),
                roll=math.pi if m.get('upside_down') else 0., yaw=float(yaw))


class BaseNode(Node):
    def __init__(self):
        super().__init__('base_node')
        p = self.declare_parameter
        p('config_dir', str(Path.home() / 'ETE-4851-Project/johnny/config'))
        p('surface', 'pavement')
        p('safety', True)
        p('safety_creep_mps', 0.0)       # forward requests <= this pass the reflex down to 0.02 m clear (Event 4 dock: 0.10)
        p('heading_hold', False)
        p('heading_hold_blend', False)
        p('heading_hold_keep_target', False)
        p('imu_yaw_variance', 0.001)     # rad^2; EKF fuses it differentially (turn rate). Replay of J1/J2: 0.001 makes
        #                                  the EKF follow the IMU turning (J1 circles +-5-10 %), not the wheel kinematics.
        p('imu_yaw_offset_rad', 0.0)
        p('imu_max_yaw_rate', 6.0)       # rad/s; faster IMU heading steps are NDOF compass snaps (J10 grass_4). 0 = off
        p('max_speed', 0.0)              # 0 = measured top speed for the surface
        # crab_* defaults below = J40b 2026-12-10 best runs (CR9 right, CL6 left); they act only with allow_crab.
        p('allow_crab', False)           # cmd_vel linear.y -> same-phase (crab) steering (Event 4 passing, 2026-12-09)
        p('crab_hold_kp', 3.0)           # 1/s: IMU heading hold while crabbing with wz ~ 0 (J40: open loop drifts); 0 = off
        p('crab_hold_max', 1.2)          # rad/s cap of that correction
        p('crab_rear_scale', CRAB_REAR_SCALES[0])        # crab only: rear axle angle x this (< 1 = rear turns less; J40b 2026-12-10: the rear
        #                                  kicks out at crab entry and the car yaws toward the crab's opposite side). 1 = off
        p('crab_rear_scale_left', CRAB_REAR_SCALES[1])   # left crabs (vy > 0) use this rear scale instead; 0 = same as crab_rear_scale
        p('crab_hold_ki', 0.0)           # 1/s^2: integral of the crab heading error (removes the P-only residual). 0 = off
        p('crab_ramp_s', 0.3)            # s: each axle eases its crab angle in over this time instead of a step. 0 = off
        p('crab_rear_lag_s', 0.07)        # s: the rear axle starts its crab this much after the front (front leads). 0 = off
        p('crab_rear_lag_left_s', 0.15)  # left crabs use this front-first lag (J40b best left CL6: 0.15; right CR9: 0.07)
        p('crab_exit_lag_s', 0.05)        # s: leaving a crab, the rear holds its angle this much longer (front centres first);
        #                                  NEGATIVE = the front holds longer (rear centres first). 0 = both together
        p('crab_exit_lag_left_s', 0.0)   # left crabs (vy > 0) use this exit lag instead (J40b best: left 0, right +0.05)
        p('crab_exit_ramp_s', 0.2)       # s: leaving a crab, each axle eases back to straight over this time. 0 + 0 = off
        cfg = Path(self.get_parameter('config_dir').value).expanduser()
        self.geometry = json.loads((cfg / 'robot_geometry.json').read_text())
        self.setup = json.loads((cfg / 'drive_setup.json').read_text())
        surface = self.get_parameter('surface').value
        self.model = DriveModel(self.geometry, self.setup, surface)
        self.max_speed = self.get_parameter('max_speed').value or self.model.top_speed
        self.mount = load_mount(cfg)
        self.allow_crab = bool(self.get_parameter('allow_crab').value)
        self.crab_lock_deg = None   # /drive/status: the dodge's lock per side (pass_planner), after the crab params below
        self.crab_hold_kp = float(self.get_parameter('crab_hold_kp').value)
        self.crab_hold_max = float(self.get_parameter('crab_hold_max').value)
        self.crab_rear_scale = float(self.get_parameter('crab_rear_scale').value)
        self.crab_hold_ki = float(self.get_parameter('crab_hold_ki').value)
        self.crab_rear_scale_left = float(self.get_parameter('crab_rear_scale_left').value)
        self.crab_lock_deg = self.crab_locks()
        self.crab_ramp_s = float(self.get_parameter('crab_ramp_s').value)
        self.crab_rear_lag_s = float(self.get_parameter('crab_rear_lag_s').value)
        self.crab_exit_lag_s = float(self.get_parameter('crab_exit_lag_s').value)
        self.crab_rear_lag_left_s = float(self.get_parameter('crab_rear_lag_left_s').value)
        self.crab_exit_ramp_s = float(self.get_parameter('crab_exit_ramp_s').value)
        self.crab_exit_lag_left_s = float(self.get_parameter('crab_exit_lag_left_s').value)
        self.crab_left = False           # the last crab went left (vy > 0)
        self.crab_last = None            # last crab axle angles (front, rear), for the staged exit
        self.crab_exit_t0 = None
        self.crab_int = 0.0              # integral of the crab heading error, rad s
        self.crab_t0 = None              # monotonic time this crab started (entry staging)
        self.add_on_set_parameters_callback(self.on_params)   # crab_* tunable live (ros2 param set)
        self.crab_yaw = None             # heading held during a crab (IMU yaw at its start)
        self.s1_axle = self.setup.get('s1_axle', 'front')
        self.safety = (SafetyReflex(self.mount, surface, creep_mps=float(self.get_parameter('safety_creep_mps').value))
                       if self.get_parameter('safety').value else None)
        self.hold = (HeadingHold(keep_target_on_stop=self.get_parameter('heading_hold_keep_target').value)
                     if self.get_parameter('heading_hold').value else None)
        self.hold_blend = self.get_parameter('heading_hold_blend').value
        # odom_encoder / odom_encoder_sign: car-only overrides (sims read encoder_forward_sign, never these).
        odom_sign = int(self.setup.get('odom_encoder_sign', self.setup['encoder_forward_sign']))
        odom_signs = self.setup.get('odom_encoder_signs')   # [E1, E2] when they count opposite ways (car-only)
        self.odom = WheelOdometry(self.geometry['encoder_counts_per_meter'], odom_sign,
                                  encoder=self.setup.get('odom_encoder', 'both'), signs=odom_signs)
        fs = self.setup['encoder_forward_sign']
        if self.odom.encoder != 'both' or self.odom.signs != (fs, fs):
            self.get_logger().warning(f'odometry uses {self.odom.encoder.upper()} (drive_setup odom_encoder), signs E1 {self.odom.signs[0]:+d} E2 {self.odom.signs[1]:+d}'
                                      f'{"" if self.odom.encoder == "both" else ": no slip check"}')

        import serial
        self.port = serial.Serial(self.setup['serial_port'], 115200, timeout=0, write_timeout=0.1, exclusive=True)
        self.port.reset_input_buffer()
        self.control = Control()
        self.control.settings.update(motor1=self.setup['motor1'], motor2=self.setup['motor2'],
                                     front=self.setup['front'], rear=self.setup['rear'],
                                     travel=int(self.setup['travel_us']),
                                     front_center=int(self.setup['front_center_us']),
                                     rear_center=int(self.setup['rear_center_us']))
        if self.setup.get('rear_axle_max_us'):   # physical rear travel limit (J40b: rubs the frame past 425 us)
            self.control.settings[('front' if self.setup.get('s1_axle', 'front') == 'rear' else 'rear') + '_max'] = \
                int(self.setup['rear_axle_max_us'])
        self.buffer = bytearray()
        self.cmd = (0.0, 0.0, 0.0)   # (v, vy, wz); vy only with allow_crab
        self.beta = 0.0              # commanded direction of travel off the heading (crab), rad
        self.cmd_time = -math.inf
        self.throttle = 0.0
        self.delta = 0.0
        self.yaw = None
        rate = self.get_parameter('imu_max_yaw_rate').value
        self.yaw_filter = HeadingJumpFilter(max_rate=rate) if rate > 0 else None
        self.fields = {}
        self.reason = 'Disarmed'
        self.safety_stop = False  # this tick the reflex cut a forward request to a stop (game_core blocked_for)
        self.last_tick = time.monotonic()

        self.odom_pub = self.create_publisher(Odometry, 'wheel/odometry', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.tilt_pub = self.create_publisher(Vector3Stamped, '/imu/tilt', 10)   # roll/pitch deg for scan_filter_node
        self.status_pub = self.create_publisher(String, 'drive/status', 10)
        self.create_subscription(TwistStamped, 'cmd_vel', self.cmd_cb, 10)
        if self.safety:
            self.create_subscription(LaserScan, 'scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(String, 'drive/steer_mode', self.mode_cb, 10)
        self.create_service(SetBool, 'drive/enable', self.enable_cb)
        self.create_timer(1.0 / float(self.geometry['command_rate_hz']), self.tick)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info(f'base_node: {surface}, top {self.max_speed:.2f} m/s, min radius '
                               f'{self.model.min_radius:.3f} m, min throttle {self.model.min_throttle:.2f}, safety {bool(self.safety)}'
                               + (f' (creep {self.safety.creep_mps:.2f} m/s)' if self.safety and self.safety.creep_mps else '')
                               + f', hold {bool(self.hold)}' + (', CRAB allowed' if self.allow_crab else ''))

    CRAB_LIVE = ('crab_hold_kp', 'crab_hold_max', 'crab_rear_scale', 'crab_rear_scale_left', 'crab_hold_ki', 'crab_ramp_s', 'crab_rear_lag_s', 'crab_rear_lag_left_s',
                 'crab_exit_lag_s', 'crab_exit_lag_left_s', 'crab_exit_ramp_s')

    def on_params(self, params):
        """Live tuning of the crab settings only; every other parameter is still read once at start."""
        for prm in params:
            if prm.name in self.CRAB_LIVE:
                val = float(prm.value)
                if not math.isfinite(val) or (val < 0 and not prm.name.startswith('crab_exit_lag')) or abs(val) > 5 or (prm.name.startswith('crab_rear_scale') and val > 1.5):
                    return SetParametersResult(successful=False, reason=f'{prm.name} out of range')
        for prm in params:
            if prm.name in self.CRAB_LIVE:
                setattr(self, prm.name, float(prm.value))
                self.get_logger().info(f'{prm.name} = {float(prm.value):g}')
        self.crab_lock_deg = self.crab_locks()
        return SetParametersResult(successful=True)

    def crab_locks(self):
        """[right, left] travel direction at full crab with the current rear scales (drive_model.crab_locks_deg)."""
        left = self.crab_rear_scale_left if self.crab_rear_scale_left > 0 else self.crab_rear_scale
        return crab_locks_deg(self.setup, self.model.lock, (self.crab_rear_scale, left))

    # --- inputs ---------------------------------------------------------------------------------
    def cmd_cb(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        v, wz = msg.twist.linear.x, msg.twist.angular.z
        vy = msg.twist.linear.y if self.allow_crab else 0.0
        if not -0.1 <= age <= 0.3 or not (math.isfinite(v) and math.isfinite(wz) and math.isfinite(vy)):
            return
        if vy == 0:   # no crab: the old clamp exactly (v * max/|v| can be 1 ulp off max_speed)
            self.cmd = (max(-self.max_speed, min(self.max_speed, v)), 0.0, wz)
        else:
            scale = min(1.0, self.max_speed / math.hypot(v, vy))
            self.cmd = (v * scale, vy * scale, wz)
        self.cmd_time = time.monotonic()

    def mode_cb(self, msg):
        mode = msg.data.strip()
        if mode == self.model.mode:
            return
        try:
            self.model.set_mode(mode)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2)
            return
        self.control.set_steer_mode(servo_mode(mode, self.setup.get('s1_axle', 'front')))
        if self.hold:
            self.hold.reset()
        self.get_logger().info(f'steer mode {mode} (min radius {self.model.radius():.2f} m)')

    def scan_cb(self, msg):
        if msg.header.frame_id != self.mount['frame']:
            return
        self.safety.update_scan(time.monotonic(), msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min)

    def enable_cb(self, req, res):
        if req.data:
            try:
                self.control.request_arm(time.monotonic())
                if self.hold:
                    self.hold.reset()
                res.success, res.message = True, 'Arming at zero throttle'
            except ValueError as exc:
                res.success, res.message = False, str(exc)
        else:
            self.disarm('Disarmed by request')
            res.success, res.message = True, 'Disarmed'
        return res

    def disarm(self, reason):
        self.control.stop()   # also re-enables both axles
        self.model.set_mode('4ws')
        self.throttle = 0.0
        self.reason = reason
        if self.hold:
            self.hold.reset()

    # --- 25 Hz loop -----------------------------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        dt = min(0.2, now - self.last_tick)
        self.last_tick = now
        try:
            self.read_serial(now)
        except RuntimeError as exc:   # wrong firmware
            self.disarm(str(exc))
        event = self.control.check_link(now)
        if event:
            self.disarm(event)
        if self.control.state == 'armed':
            self.drive(now, dt)
        else:
            self.safety_stop = False
        try:
            self.port.write(self.control.next_frame())
        except Exception as exc:  # serial write timeout / unplugged
            self.disarm(f'Serial write failed: {exc}')

    def drive(self, now, dt):
        v, vy, wz = self.cmd if now - self.cmd_time <= CMD_TIMEOUT else (0.0, 0.0, 0.0)
        crab = bool(vy) and self.model.mode == '4ws'
        if crab:
            if self.crab_t0 is None:
                self.crab_t0 = now
            wz = self.crab_hold(wz, dt)
        else:
            self.crab_yaw = None
            self.crab_t0 = None
            self.crab_int = 0.0
        angles = self.model.axle_angles(v, vy, wz) if crab else None
        rear_scale = self.crab_rear_scale_left if vy > 0 and self.crab_rear_scale_left > 0 else self.crab_rear_scale
        if angles and rear_scale != 1.0:
            angles = (angles[0], math.atan(math.tan(angles[1]) * rear_scale))
        rear_lag = self.crab_rear_lag_left_s if vy > 0 else self.crab_rear_lag_s
        if angles and (self.crab_ramp_s > 0 or rear_lag > 0):
            age = now - self.crab_t0
            angles = stage_axles(*angles, ramp_fraction(age, self.crab_ramp_s),
                                 ramp_fraction(age - rear_lag, self.crab_ramp_s))
        # Staged crab EXIT (J40b 2026-12-10 video: the rear centred before the front, the car turned toward the crab
        # side): straight driving right after a crab first brings the front back, the rear follows crab_exit_lag_s later.
        exiting = False
        if crab:
            self.crab_exit_t0 = None
            self.crab_last = angles
            self.crab_left = vy > 0
        elif (self.crab_last and ((self.crab_exit_lag_left_s if self.crab_left else self.crab_exit_lag_s) != 0 or self.crab_exit_ramp_s > 0) and abs(wz) <= 0.05
              and abs(v) >= self.model.min_speed and self.model.mode == '4ws'):
            if self.crab_exit_t0 is None:
                self.crab_exit_t0 = now
            age = now - self.crab_exit_t0
            lag = self.crab_exit_lag_left_s if self.crab_left else self.crab_exit_lag_s
            f_front = 1.0 - ramp_fraction(age - max(0.0, -lag), self.crab_exit_ramp_s)
            f_rear = 1.0 - ramp_fraction(age - max(0.0, lag), self.crab_exit_ramp_s)
            if f_front > 0 or f_rear > 0:
                f0, r0 = self.crab_last
                angles = (math.atan(math.tan(f0) * f_front), math.atan(math.tan(r0) * f_rear))
                exiting = True
            else:
                self.crab_last = self.crab_exit_t0 = None
        else:
            self.crab_last = self.crab_exit_t0 = None
        if angles:
            front, rear = angles
            self.beta = math.atan((math.tan(front) + math.tan(rear)) / 2)
        elif not crab:
            self.beta = 0.0
        self.safety_stop = False
        limited = False
        if self.safety and v != 0:
            path = math.copysign(math.hypot(v, vy), v) if crab else v
            limit = self.safety.speed_limit(now, path, self.beta if (crab or exiting) and v > 0 else 0.0)
            if abs(path) > limit:
                limited = True
                self.safety_stop = v > 0 and limit < self.model.min_speed
                scale = limit / abs(path)
                v, vy = v * scale, vy * scale
                self.reason = f'Safety limit {limit:.2f} m/s'
        if not limited and self.reason.startswith('Safety limit'):
            # 2026-12-09: the reason used to stick after the obstacle had gone, and goal_follower turns StallBoost
            # off while it reads 'Safety...': one clip disabled the grass stall boost for the rest of the run.
            self.reason = 'Armed'
        if crab or exiting:
            # Path speed = wheel speed (all wheels roll along the travel direction). Heading hold is off while
            # crabbing. Below min_speed keep the last axle angles (no servo chatter), as delta_for does.
            path = math.copysign(math.hypot(v, vy), v) if abs(v) >= self.model.min_speed else 0.0
            if angles:
                pf, pr = self.model.axle_values(*angles)
                s1, s2 = (pr, pf) if self.s1_axle == 'rear' else (pf, pr)
                self.control.steer_channels(s1, s2)
                self.delta = self.model.delta_from_steering((pf + pr) / 2)
            self.throttle = self.model.ramp(self.throttle, self.model.throttle_for(path), dt)
            self.control.drive(round(self.throttle * 100, 1))
            return
        delta = self.model.delta_for(v, wz, self.delta)
        if self.hold:
            # In the race, bounded camera steering is feed-forward over the
            # same straight heading reference. A camera dropout removes trim.
            delta += self.hold.correction(v, 0.0 if self.hold_blend else wz, self.yaw, dt, self.model)
        self.delta = max(-self.model.lock, min(self.model.lock, delta))
        self.throttle = self.model.ramp(self.throttle, self.model.throttle_for(v, self.delta), dt)
        self.control.drive(round(self.throttle * 100, 1))
        self.control.steer(self.model.steering_for(self.delta))

    def crab_hold(self, wz, dt=0.0):
        """Heading hold while crabbing: a commanded wz (|wz| > 0.05) is a wanted turn and moves the target; otherwise
        hold the IMU heading from the crab start with a P term (J40: open-loop crab turned 3.5-44 deg)."""
        if self.yaw is None or self.crab_hold_kp <= 0:
            return wz
        if abs(wz) > 0.05 or self.crab_yaw is None:
            self.crab_yaw = self.yaw
            self.crab_int = 0.0
            return wz
        err = math.atan2(math.sin(self.crab_yaw - self.yaw), math.cos(self.crab_yaw - self.yaw))
        u = self.crab_hold_kp * err
        if self.crab_hold_ki > 0:   # anti-windup: the integral alone never asks more than crab_hold_max
            cap = self.crab_hold_max / self.crab_hold_ki
            self.crab_int = max(-cap, min(cap, self.crab_int + err * dt))
            u += self.crab_hold_ki * self.crab_int
        return wz + max(-self.crab_hold_max, min(self.crab_hold_max, u))

    def read_serial(self, now):
        self.buffer += self.port.read(4096)
        if len(self.buffer) > 8192:
            self.buffer = self.buffer[-2048:]
        *lines, rest = self.buffer.split(b'\n')
        self.buffer = bytearray(rest)
        for raw in lines:
            line = raw.decode('ascii', 'ignore').strip()
            event = self.control.receive(line, now)
            if event:
                self.reason = event
            if line.startswith('H=') and ' E1=' in line and ' CMDERR=' in line:
                try:
                    self.telemetry(dict(part.split('=', 1) for part in line.split() if '=' in part), now)
                except (ValueError, KeyError):
                    pass

    def telemetry(self, f, now):
        self.fields = f
        stamp = self.get_clock().now().to_msg()
        steering = steering_from_pulses(int(f['S1']), int(f['S2']), self.setup,
                                        servo_mode(self.model.mode, self.setup.get('s1_axle', 'front')))
        delta = self.model.delta_from_steering(steering) if steering is not None else 0.0
        beta = 0.0
        if self.allow_crab and self.model.mode == '4ws':
            values = axle_values_from_pulses(int(f['S1']), int(f['S2']), self.setup)
            if values:
                beta = self.model.slip_angle(*values)
                beta = beta if abs(beta) > 0.02 else 0.0   # servo rounding / play on an opposite-phase pair
        if self.odom.update(now, int(f['E1']), int(f['E2']), delta, self.model, beta):
            self.publish_odom(stamp)
        if f.get('VALID') == '1' and f.get('ERR') == '000':
            raw = compass_to_yaw(float(f['H']), self.get_parameter('imu_yaw_offset_rad').value)
            if self.yaw_filter:
                jumps = self.yaw_filter.jumps
                raw = self.yaw_filter.update(now, raw)
                if self.yaw_filter.jumps > jumps:
                    self.get_logger().warning(f'IMU heading jump removed (total {self.yaw_filter.jumps})',
                                           throttle_duration_sec=1.0)
            self.yaw = raw
            self.publish_imu(stamp)
            try:   # car roll/pitch (deg, as the board sends R/P) for the LiDAR ground-ring cut (2026-12-11)
                t = Vector3Stamped()
                t.header.stamp, t.header.frame_id = stamp, 'base_link'
                t.vector.x, t.vector.y = float(f['R']), float(f['P'])
                self.tilt_pub.publish(t)
            except (KeyError, ValueError):
                pass

    # --- outputs --------------------------------------------------------------------------------
    def publish_odom(self, stamp):
        o = self.odom
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, 'odom', 'base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y = o.x, o.y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(o.yaw / 2), math.cos(o.yaw / 2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = o.v * math.cos(o.beta), o.wz
        msg.twist.twist.linear.y = o.v * math.sin(o.beta)   # crab only (allow_crab); 0 otherwise
        var_v, var_w = o.covariances()
        big = 1e3
        msg.pose.covariance = [big if i % 7 == 0 else 0.0 for i in range(36)]  # pose: use twist, not pose
        tw = [0.0] * 36
        tw[0], tw[7], tw[14], tw[21], tw[28], tw[35] = var_v, 1e-4, 1e-4, 1e-4, 1e-4, var_w  # vy known (0, or the crab readback)
        msg.twist.covariance = tw
        self.odom_pub.publish(msg)

    def publish_imu(self, stamp):
        msg = Imu()
        msg.header.stamp, msg.header.frame_id = stamp, 'imu_link'
        msg.orientation.z, msg.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        oc = [0.0] * 9
        oc[0], oc[4], oc[8] = 1e3, 1e3, self.get_parameter('imu_yaw_variance').value  # roll/pitch not provided
        msg.orientation_covariance = oc
        msg.angular_velocity_covariance[0] = -1.0     # FW9 sends no gyro rates (FW10 pending)
        msg.linear_acceleration_covariance[0] = -1.0
        self.imu_pub.publish(msg)

    def publish_status(self):
        f = self.fields
        status = dict(state=self.control.state, reason=self.reason, throttle=round(self.throttle, 3),
                      heading_hold=bool(self.hold), heading_hold_blend=bool(self.hold and self.hold_blend),
                      steering=round(self.control.steering, 3), steer_mode=self.model.mode,
                      crab_deg=round(math.degrees(self.beta), 1) if self.allow_crab else None,
                      crab_lock_deg=self.crab_lock_deg if self.allow_crab else None,
                      v=round(self.odom.v, 3),
                      slipping=self.odom.slipping, cmd_age=round(time.monotonic() - self.cmd_time, 2)
                      if math.isfinite(self.cmd_time) else None,
                      safety_stop=self.safety_stop,
                      clear_ahead=round(self.safety.clear_distance, 2) if self.safety and
                      math.isfinite(self.safety.clear_distance) else None,
                      cal=f.get('CAL'), cmderr=f.get('CMDERR'), fw=f.get('FW'),
                      pulses=[f.get('S1'), f.get('S2')],
                      imu_jumps=self.yaw_filter.jumps if self.yaw_filter else None)  # servo readback S1, S2 (us); see drive_setup s1_axle
        self.status_pub.publish(String(data=json.dumps(status)))

    def shutdown(self):
        self.control.stop()
        for _ in range(3):
            try:
                self.port.write(self.control.next_frame())
            except Exception:
                break
            time.sleep(0.04)
        self.port.close()


def main():
    rclpy.init()
    node = BaseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
