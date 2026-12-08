#!/usr/bin/env python3
"""J8: command watchdog ON THE GROUND. Drive straight, stop sending commands, the car must coast to a stop.

Start first (Pi):  NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh
                   ros2 launch robot_bringup car.launch.py safety:=false
Then (second terminal, ROS + ros2_ws/install sourced):
                   python3 ~/ETE-4851-Project/johnny/diagnostics/watchdog_ground_check.py
--dry-run checks topics/status without arming.

Steps: arm -> straight at --speed for --drive-s (no steering) -> stop publishing /cmd_vel (no zero command, the
watchdog must do it) -> log /wheel/odometry until the car has stood still for 0.5 s -> disarm.
Needs >= 3 m clear in front. Ctrl+C at any time disarms. Odometry samples go to ~/test_logs/watchdog_ground_*.csv.
Pass: throttle 0 within 1.1 s of the last command (0.5 s watchdog + 2 Hz status) and the car stopped within 3 s.
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


class Check(Node):
    def __init__(self):
        super().__init__('watchdog_ground_check')
        self.status = None
        self.cmd = None  # (v, wz) or None = not publishing
        self.odom = None  # (t, x, y, v)
        self.log = []     # (t, x, y, v) while logging
        self.logging = False
        self.lock = threading.Lock()
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(String, 'drive/status', self.on_status, 10)
        self.create_subscription(Odometry, 'wheel/odometry', self.on_odom, 20)
        self.enable = self.create_client(SetBool, 'drive/enable')
        self.create_timer(0.04, self.tick)  # 25 Hz like Nav2

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        s = (time.monotonic(), p.x, p.y, msg.twist.twist.linear.x)
        with self.lock:
            self.odom = s
            if self.logging:
                self.log.append(s)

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


def wait_for(pred, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.02)
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--speed', type=float, default=0.3, help='m/s, max 0.6')
    ap.add_argument('--drive-s', type=float, default=2.0, help='seconds of commanded driving, max 4')
    a = ap.parse_args()
    a.speed = max(0.1, min(a.speed, 0.6))
    a.drive_s = max(0.5, min(a.drive_s, 4.0))
    rclpy.init()
    n = Check()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    results = dict(speed_cmd=a.speed, drive_s=a.drive_s)
    armed = False
    try:
        if not wait_for(lambda: n.status is not None, 5.0):
            print('No /drive/status. Start: ros2 launch robot_bringup car.launch.py safety:=false')
            return 1
        print('status:', json.dumps(n.status))
        if n.status.get('fw') != '9' or n.status.get('cmderr') != '000':
            print('Board not FW9 or command errors present - stop here.')
            return 1
        if not wait_for(lambda: n.odom is not None, 3.0):
            print('No /wheel/odometry - stop here.')
            return 1
        if a.dry_run:
            print('dry run: status and odometry OK, not arming.')
            return 0
        print(f'Will drive straight at {a.speed} m/s for {a.drive_s} s (~{a.speed * a.drive_s:.1f} m), then go silent.')
        if not ask('Car ON THE GROUND, >= 3 m clear ahead, wheels straight, someone ready to grab it?'):
            return 1
        ok, msg = n.call_enable(True)
        print('arm:', ok, msg)
        if not ok or not wait_for(lambda: n.status.get('state') == 'armed', 2.0):
            print('Did not arm:', n.status)
            return 1
        armed = True
        with n.lock:
            start = n.odom
        n.cmd = (a.speed, 0.0)
        time.sleep(a.drive_s)
        results['throttle_while_driving'] = n.status.get('throttle')
        with n.lock:
            cut = n.odom
            n.log = [cut]
            n.logging = True
        t0 = time.monotonic()
        n.cmd = None  # stop publishing: watchdog must stop the car
        results['v_at_cut'] = round(cut[3], 3)
        results['driven_m'] = round(math.hypot(cut[1] - start[1], cut[2] - start[2]), 3)

        stopped = wait_for(lambda: n.status.get('throttle') == 0, 3.0)
        results['throttle_zero_s'] = round(time.monotonic() - t0, 2) if stopped else None

        # Car is stopped once |v| < 0.02 m/s continuously for 0.5 s.
        still_since = None
        t_stop = None
        end = t0 + 6.0
        while time.monotonic() < end:
            with n.lock:
                s = n.odom
            if abs(s[3]) < 0.02:
                still_since = still_since or s[0]
                if s[0] - still_since >= 0.5:
                    t_stop = still_since
                    break
            else:
                still_since = None
            time.sleep(0.02)
        with n.lock:
            n.logging = False
            final = n.odom
            log = list(n.log)
        results['stop_s'] = round(t_stop - t0, 2) if t_stop else None
        results['coast_m'] = round(math.hypot(final[1] - cut[1], final[2] - cut[2]), 3)
        results['state_after'] = n.status.get('state')
        results['reason_after'] = n.status.get('reason')
        results['cmderr_after'] = n.status.get('cmderr')
        results['watchdog_ok'] = bool(abs(cut[3]) >= 0.1 and stopped and results['throttle_zero_s'] <= 1.1 and t_stop and t_stop - t0 <= 3.0)

        os.makedirs(os.path.expanduser('~/test_logs'), exist_ok=True)
        path = os.path.expanduser(time.strftime('~/test_logs/watchdog_ground_%Y%m%d_%H%M%S.csv'))
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_since_cut_s', 'x', 'y', 'v'])
            for t, x, y, v in log:
                w.writerow([round(t - t0, 3), round(x, 4), round(y, 4), round(v, 4)])
        results['csv'] = path
    except KeyboardInterrupt:
        print('\nInterrupted.')
    finally:
        n.cmd = None
        if armed:
            ok, msg = n.call_enable(False)
            print('disarm:', ok, msg)
    print('RESULTS', json.dumps(results))
    if results.get('watchdog_ok') is False:
        print('WATCHDOG FAIL - do not run autonomous drives (J9/J10) until fixed.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
