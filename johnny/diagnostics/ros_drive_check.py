#!/usr/bin/env python3
"""J16 (+ J8): first ROS drive of the real car, WHEELS IN THE AIR. Guided; asks you to confirm each step.

Start first (Pi):  NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh
                   ros2 launch robot_bringup car.launch.py safety:=false
Then (second terminal, ROS + ros2_ws/install sourced):
                   python3 ~/ETE-4851-Project/johnny/diagnostics/ros_drive_check.py
--dry-run checks topics and status without arming.

Steps: arm -> 0.3 m/s forward 2 s (wheels must spin FORWARD) -> 0.3 m/s + left turn 2 s (front wheels must point
LEFT, rear wheels RIGHT) -> stop publishing: throttle must be 0 within 0.5 s (watchdog, J8) -> disarm.
Ctrl+C at any time disarms. Results are printed for SHARED_NOTES.
"""
import argparse
import json
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


class Check(Node):
    def __init__(self):
        super().__init__('ros_drive_check')
        self.status = None
        self.status_time = 0.0
        self.cmd = None  # (v, wz) or None = not publishing
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(String, 'drive/status', self.on_status, 10)
        self.enable = self.create_client(SetBool, 'drive/enable')
        self.create_timer(0.04, self.tick)  # 25 Hz like Nav2

    def on_status(self, msg):
        self.status = json.loads(msg.data)
        self.status_time = time.monotonic()

    def tick(self):
        if self.cmd is None:
            return
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x, m.twist.angular.z = self.cmd
        self.pub.publish(m)

    def call_enable(self, on):
        if not self.enable.wait_for_service(timeout_sec=3.0):
            return False, 'drive/enable not available - is car.launch.py running?'
        fut = self.enable.call_async(SetBool.Request(data=on))
        end = time.monotonic() + 3.0
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        r = fut.result()
        return (r.success, r.message) if r else (False, 'no reply')


def ask(q):
    try:
        return input(q + ' [y/n] ').strip().lower().startswith('y')
    except EOFError:
        return False


def wait_status(n, key, ok, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if n.status and ok(n.status.get(key)):
            return True
        time.sleep(0.02)
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    rclpy.init()
    n = Check()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    results = {}
    try:
        if not wait_status(n, 'state', lambda s: s is not None, 5.0):
            print('No /drive/status. Start: ros2 launch robot_bringup car.launch.py safety:=false')
            return 1
        print('status:', json.dumps(n.status))
        if n.status.get('fw') != '9' or n.status.get('cmderr') != '000':
            print('Board not FW9 or command errors present - stop here.')
            return 1
        if a.dry_run:
            print('dry run: topics OK, not arming.')
            return 0
        if not ask('Are ALL FOUR WHEELS OFF THE GROUND and hands clear?'):
            return 1
        ok, msg = n.call_enable(True)
        print('arm:', ok, msg)
        if not ok or not wait_status(n, 'state', lambda s: s == 'armed', 2.0):
            print('Did not arm:', n.status)
            return 1
        n.cmd = (0.3, 0.0)
        wait_status(n, 'throttle', lambda t: t and t > 0, 2.0)
        time.sleep(2.0)
        results['forward_throttle'] = n.status.get('throttle')
        results['forward_v_measured'] = n.status.get('v')
        n.cmd = (0.0, 0.0)
        time.sleep(0.5)
        results['wheels_forward'] = ask(f'Did the wheels spin FORWARD? (measured v {results["forward_v_measured"]} m/s)')
        n.cmd = (0.3, 0.5)
        time.sleep(2.0)
        results['left_steering_value'] = n.status.get('steering')
        n.cmd = (0.0, 0.0)
        time.sleep(0.3)
        results['front_points_left'] = ask('While turning: did the FRONT wheels point LEFT (and the rear RIGHT)?')
        n.cmd = (0.3, 0.0)
        time.sleep(1.5)
        t0 = time.monotonic()
        n.cmd = None   # stop publishing: watchdog
        stopped = wait_status(n, 'throttle', lambda t: t == 0, 2.0)
        results['watchdog_throttle_zero_s'] = round(time.monotonic() - t0, 2) if stopped else None
        results['watchdog_ok'] = bool(stopped and time.monotonic() - t0 <= 0.5 + 0.6)  # 0.5 s + status period
    except KeyboardInterrupt:
        print('\nInterrupted.')
    finally:
        n.cmd = None
        ok, msg = n.call_enable(False)
        print('disarm:', ok, msg)
    print('RESULTS', json.dumps(results))
    if results.get('front_points_left') is False:
        print('Steering is mirrored: set "steer_left_sign": 1 in johnny/config/drive_setup.json and rerun.')
    if results.get('wheels_forward') is False:
        print('Drive direction is reversed: check motor1/motor2 and encoder_forward_sign in drive_setup.json.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
