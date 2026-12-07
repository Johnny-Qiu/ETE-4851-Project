#!/usr/bin/env python3
"""J8: command watchdog ON THE GROUND. Drive straight, then stop publishing /cmd_vel: the car must coast to a stop.

Needs ~4 m of clear, flat pavement ahead (0.3 m/s x 2 s drive + coast). Someone stands by the car, ready to lift it.
Start first (Pi):  NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh
                   ros2 launch robot_bringup car.launch.py            (safety ON: LiDAR still limits speed)
Then (second terminal, ROS + ros2_ws/install sourced):
                   python3 ~/ETE-4851-Project/johnny/diagnostics/ground_watchdog_check.py [--speed 0.3] [--runs 3]

Each run: arm -> /cmd_vel speed for 2 s -> stop publishing -> time until base node throttle 0 (expect <= 0.5 s
watchdog + status period), time until encoder v ~ 0, coast distance from /wheel/odometry -> disarm.
Compare coast distance with the J7 table in robot_hardware/safety.py (pavement 0.39 m/s -> 0.06 m).
Ctrl+C at any time disarms. Paste the RESULTS lines to Claude.
"""
import argparse
import json
import math
import sys
import threading
import time

import rclpy
from nav_msgs.msg import Odometry

from ros_drive_check import Check, ask, wait_status


class GroundCheck(Check):
    def __init__(self):
        super().__init__()
        self.xy = None
        self.create_subscription(Odometry, 'wheel/odometry', self.on_odom, 10)

    def on_odom(self, msg):
        self.xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)


def one_run(n, speed):
    r = {}
    ok, msg = n.call_enable(True)
    if not ok or not wait_status(n, 'state', lambda s: s == 'armed', 2.0):
        r['error'] = f'did not arm: {msg} {n.status}'
        return r
    n.cmd = (speed, 0.0)
    time.sleep(2.0)
    r['v_before'] = n.status.get('v')
    r['throttle_before'] = n.status.get('throttle')
    r['clear_ahead'] = n.status.get('clear_ahead')
    xy0, t0 = n.xy, time.monotonic()
    n.cmd = None  # stop publishing: watchdog
    if wait_status(n, 'throttle', lambda t: t == 0, 2.0):
        r['throttle_zero_s'] = round(time.monotonic() - t0, 2)
    if wait_status(n, 'v', lambda v: v is not None and abs(v) < 0.02, 4.0):
        r['stopped_s'] = round(time.monotonic() - t0, 2)
    time.sleep(0.5)
    if xy0 and n.xy:
        r['coast_m'] = round(math.dist(xy0, n.xy), 3)
    r['state_after'] = n.status.get('state')
    r['ok'] = bool(r.get('throttle_zero_s') is not None and r['throttle_zero_s'] <= 1.1
                   and r.get('stopped_s') is not None)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--runs', type=int, default=3)
    a = ap.parse_args()
    if not 0 < a.speed <= 0.8:
        print('--speed must be in (0, 0.8] m/s for this test')
        return 1
    rclpy.init()
    n = GroundCheck()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    try:
        if not wait_status(n, 'state', lambda s: s is not None, 5.0):
            print('No /drive/status. Start: ros2 launch robot_bringup car.launch.py')
            return 1
        print('status:', json.dumps(n.status))
        if n.status.get('fw') != '9' or n.status.get('cmderr') != '000':
            print('Board not FW9 or command errors present - stop here.')
            return 1
        for i in range(a.runs):
            if not ask(f'Run {i + 1}/{a.runs}: car ON THE GROUND, ~4 m clear ahead, someone next to it?'):
                break
            r = one_run(n, a.speed)
            n.cmd = None
            print('disarm:', *n.call_enable(False))
            print('RESULTS', json.dumps(dict(run=i + 1, speed=a.speed, **r)))
    except KeyboardInterrupt:
        print('\nInterrupted.')
    finally:
        n.cmd = None
        print('disarm:', *n.call_enable(False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
