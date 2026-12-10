#!/usr/bin/env python3
"""Crab (same-phase) steering check for base_node allow_crab (2026-12-09, Event 4 passing). Guided, asks before arming.

Start first (Pi):  NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh
                   ros2 launch robot_bringup car.launch.py surface:=grass allow_crab:=true
Then (second terminal, ROS + ros2_ws/install sourced):
                   python3 ~/ETE-4851-Project/johnny/diagnostics/crab_test.py --air         # wheels off the ground first
                   python3 ~/ETE-4851-Project/johnny/diagnostics/crab_test.py --speed 0.6   # on grass, 6 m clear ahead

--air: 0.3 m/s crab LEFT 2 s, then RIGHT 2 s; you confirm that all four wheels point the same way (left, then right).
Drive (default): straight --lead-s, crab --side for --crab-s at --angle-deg (<= the 15.8 deg lock), straight --tail-s,
stop. Put the car on a tape line, mark the start. Afterwards measure by tape: forward distance and sideways offset
of the same bumper corner, and whether the heading changed (it should not). The script prints what the wheel
odometry and the EKF think (/wheel/odometry, /odometry/filtered), plus the expected offset, for SHARED_NOTES.
Ctrl+C disarms.
"""
import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

LOCK_DEG = json.loads((Path(__file__).resolve().parents[1] / 'config' / 'robot_geometry.json').read_text())['steering_lock_angle_deg']


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Crab(Node):
    def __init__(self):
        super().__init__('crab_test')
        self.status = None
        self.cmd = None  # (v, vy, wz) or None = not publishing
        self.poses = {}
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(String, 'drive/status', self.on_status, 10)
        for topic in ('wheel/odometry', 'odometry/filtered'):
            self.create_subscription(Odometry, topic, lambda m, t=topic: self.on_odom(t, m), 10)
        self.enable = self.create_client(SetBool, 'drive/enable')
        self.create_timer(0.04, self.tick)

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def on_odom(self, topic, m):
        p = m.pose.pose
        self.poses[topic] = (p.position.x, p.position.y, yaw_of(p.orientation))

    def tick(self):
        if self.cmd is None:
            return
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = self.cmd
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


def relative(start, end):
    """end pose in the start pose's frame: (forward m, left m, heading change deg)."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    dyaw = math.atan2(math.sin(end[2] - start[2]), math.cos(end[2] - start[2]))
    return round(c * dx + s * dy, 3), round(-s * dx + c * dy, 3), round(math.degrees(dyaw), 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--air', action='store_true', help='wheels off the ground: direction check only')
    ap.add_argument('--speed', type=float, default=0.6, help='forward speed m/s (<= 1.5)')
    ap.add_argument('--angle-deg', type=float, default=15.0, help=f'crab angle off the heading (<= {LOCK_DEG})')
    ap.add_argument('--side', choices=('left', 'right'), default='left')
    ap.add_argument('--lead-s', type=float, default=1.5)
    ap.add_argument('--crab-s', type=float, default=2.0)
    ap.add_argument('--tail-s', type=float, default=1.0)
    a = ap.parse_args()
    if not 0 < a.speed <= 1.5 or not 0 < a.angle_deg <= LOCK_DEG:
        print(f'speed must be 0-1.5 m/s and angle 0-{LOCK_DEG} deg')
        return 1
    # Keep the ROS context alive on Ctrl+C so the disarm in `finally` runs (same fix as game_go, a236ed4).
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Crab()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    try:
        end = time.monotonic() + 5
        while n.status is None and time.monotonic() < end:
            time.sleep(0.05)
        if n.status is None:
            print('No /drive/status. Start: ros2 launch robot_bringup car.launch.py surface:=grass allow_crab:=true')
            return 1
        if n.status.get('crab_deg') is None:
            print('base_node runs WITHOUT allow_crab (status has no crab_deg): relaunch car.launch.py allow_crab:=true')
            return 1
        q = ('Are ALL FOUR WHEELS OFF THE GROUND and hands clear?' if a.air else
             f'Car on the tape line, {a.speed * (a.lead_s + a.crab_s + a.tail_s) + 2:.0f} m clear ahead and to the {a.side}?')
        if not ask(q):
            return 1
        ok, msg = n.call_enable(True)
        print('arm:', ok, msg)
        end = time.monotonic() + 2
        while (n.status or {}).get('state') != 'armed' and time.monotonic() < end:
            time.sleep(0.02)
        if (n.status or {}).get('state') != 'armed':
            print('Did not arm:', n.status)
            return 1
        sign = 1 if a.side == 'left' else -1
        if a.air:
            results = {}
            for side, s in (('LEFT', 1), ('RIGHT', -1)):
                v = 0.3
                n.cmd = (v, s * v * math.tan(math.radians(a.angle_deg)), 0.0)
                time.sleep(2.0)
                results[f'crab_deg_{side.lower()}'] = n.status.get('crab_deg')
                results[f'pulses_{side.lower()}'] = n.status.get('pulses')
                n.cmd = (0.0, 0.0, 0.0)
                results[f'all_wheels_{side.lower()}'] = ask(f'Did ALL FOUR wheels point {side} (same way, front and rear)?')
            n.cmd = None
            print('RESULT', json.dumps(results))
            return 0
        start = dict(n.poses)
        v = a.speed
        vy = sign * v * math.tan(math.radians(a.angle_deg))
        n.cmd = (v, 0.0, 0.0)
        time.sleep(a.lead_s)
        crab_start = dict(n.poses)
        n.cmd = (v, vy, 0.0)
        time.sleep(a.crab_s)
        crab_end = dict(n.poses)
        status_in_crab = dict(n.status or {})
        n.cmd = (v, 0.0, 0.0)
        time.sleep(a.tail_s)
        n.cmd = (0.0, 0.0, 0.0)
        time.sleep(1.0)
        n.cmd = None
        final = dict(n.poses)
        expected_side = sign * math.hypot(v, vy) * math.sin(math.radians(a.angle_deg)) * a.crab_s
        results = dict(speed=v, angle_deg=a.angle_deg, side=a.side, crab_s=a.crab_s,
                       expected_sideways_m=round(expected_side, 2),
                       crab_deg_reported=status_in_crab.get('crab_deg'), reason=status_in_crab.get('reason'))
        for topic in ('wheel/odometry', 'odometry/filtered'):
            if topic in start and topic in final:
                results[topic] = dict(total=relative(start[topic], final[topic]),
                                      crab_leg=relative(crab_start[topic], crab_end[topic]))
        print('RESULT (forward m, left m, heading change deg)', json.dumps(results))
        print('Now measure by tape: forward distance, sideways offset, heading change; add them to the J row.')
        return 0
    except KeyboardInterrupt:
        return 1
    finally:
        n.cmd = None
        print('disarm:', *n.call_enable(False))
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
