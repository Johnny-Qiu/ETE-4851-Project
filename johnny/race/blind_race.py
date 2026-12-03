#!/usr/bin/env python3
"""Event 2 WITHOUT cameras: IMU heading hold keeps it straight, wheel odometry turns it around. Ctrl+C disarms.

Start first (Pi, nothing else driving - stop race_car.launch.py, its race_runner also publishes /cmd_vel):
    ros2 launch robot_hardware base.launch.py safety:=false heading_hold:=true
Then:
    python3 ~/ETE-4851-Project/johnny/race/blind_race.py --speed 0.5

Stage: front tire edge ON the start line, car aimed straight up the lane (it holds the heading it starts with).
s = front tire edge distance past the start line, from wheel odometry along the car's x.
UP:     drive at --speed until s >= course + overshoot - coast distance (flat J7 coast, scales with v^2)
CREEP:  if it stopped short (uphill stops sooner), 0.5 m/s until s >= course + overshoot
TOP:    wait until stopped
DOWN:   reverse at --speed until the whole car is back behind the start line (s <= -0.1), then throttle 0
Stops + disarms on: stall (commanding but not moving 1.5 s), timeout, Ctrl+C, lost /drive/status.
Logs ~/test_logs/blind_<time>.csv + SUMMARY line.
"""
import argparse
import csv
import json
import math
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import SetBool

TOP_SPEED = 1.67      # m/s pavement, robot_geometry.json drive_calibration
COAST_M = 0.37        # coast-to-stop distance from top speed, flat pavement (J7)


class Blind(Node):
    def __init__(self):
        super().__init__('blind_race')
        self.v, self.s, self.last, self.drive, self.drive_t, self.yaw = 0.0, 0.0, None, {}, 0.0, None
        self.cmd = None
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'wheel/odometry', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, 'drive/status', self.on_drive, 10)
        self.enable = self.create_client(SetBool, 'drive/enable')
        self.create_timer(0.04, self.tick)

    def on_odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        v = m.twist.twist.linear.x
        if self.last is not None and 0 < t - self.last[0] < 0.5:
            self.s += 0.5 * (v + self.last[1]) * (t - self.last[0])
        self.last, self.v = (t, v), v

    def on_drive(self, m):
        self.drive, self.drive_t = json.loads(m.data), time.monotonic()

    def tick(self):
        if self.cmd is None:
            return
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = float(self.cmd)   # angular.z stays 0 -> base heading hold keeps the start heading
        self.pub.publish(m)


def call_enable(n, on, timeout=3.0):
    if not n.enable.wait_for_service(timeout_sec=timeout):
        return False, 'drive/enable not available - start base.launch.py'
    fut = n.enable.call_async(SetBool.Request(data=on))
    end = time.monotonic() + timeout
    while not fut.done() and time.monotonic() < end:
        time.sleep(0.02)
    r = fut.result()
    return (r.success, r.message) if r else (False, 'no reply')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.5, help='fraction of top speed, both legs (0.2-1.0)')
    ap.add_argument('--course', type=float, default=28.96, help='start line to turnaround tape, m (1140 in)')
    ap.add_argument('--overshoot', type=float, default=0.4, help='how far past the tape the front edge aims, m')
    ap.add_argument('--down-speed', type=float, default=None, help='reverse fraction (default = --speed)')
    ap.add_argument('--timeout', type=float, default=90.0)
    a = ap.parse_args()
    speed = max(0.2, min(1.0, a.speed)) * TOP_SPEED
    down = max(0.2, min(1.0, a.down_speed if a.down_speed else a.speed)) * TOP_SPEED
    target = a.course + a.overshoot
    rclpy.init()
    n = Blind()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    time.sleep(1.5)
    logs = Path.home() / 'test_logs'
    logs.mkdir(exist_ok=True)
    name = logs / time.strftime('blind_%Y%m%d_%H%M%S')
    armed, phases = False, []
    try:
        d = n.drive
        print('status:', json.dumps(d))
        if d.get('fw') != '9':
            print('No FW9 /drive/status: start  ros2 launch robot_hardware base.launch.py safety:=false heading_hold:=true')
            return 1
        print(f'UP at {speed:.2f} m/s to {target:.2f} m, DOWN at {down:.2f} m/s. Heading hold must be ON in base_node.')
        if input('Front tires on the start line, aimed straight, lane clear, Ctrl+C ready? [y/n] ').strip().lower()[:1] != 'y':
            return 1
        ok, msg = call_enable(n, True)
        print('arm:', ok, msg)
        end = time.monotonic() + 2.0
        while n.drive.get('state') != 'armed' and time.monotonic() < end:
            time.sleep(0.02)
        if n.drive.get('state') != 'armed':
            print('did not arm:', n.drive)
            return 1
        armed = True
        time.sleep(0.5)
        n.s = 0.0
        t0 = time.monotonic()
        phase, phase_t, still_t, max_v = 'UP', t0, None, 0.0
        phases.append((0.0, 'UP', 0.0))
        with open(f'{name}.csv', 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(['t', 'phase', 'cmd', 's', 'v', 'throttle', 'steering', 'heading', 'drive_state', 'reason'])
            while True:
                now = time.monotonic()
                t, s, v = now - t0, n.s, n.v
                max_v = max(max_v, abs(v))
                new = phase
                if phase == 'UP':
                    n.cmd = speed
                    if s >= target - COAST_M * (abs(v) / TOP_SPEED) ** 2:
                        new = 'COAST_TOP'
                elif phase == 'COAST_TOP':
                    n.cmd = 0.0
                    if abs(v) < 0.03:
                        new = 'TOP' if s >= a.course + 0.05 else 'CREEP'
                elif phase == 'CREEP':
                    n.cmd = 0.5
                    if s >= target:
                        new = 'TOP_STOP'
                elif phase == 'TOP_STOP':
                    n.cmd = 0.0
                    if abs(v) < 0.03:
                        new = 'TOP'
                elif phase == 'TOP':
                    n.cmd = 0.0
                    if now - phase_t > 0.3:
                        new = 'DOWN'
                elif phase == 'DOWN':
                    n.cmd = -down
                    if s <= -0.1:
                        new = 'FINISH'
                elif phase == 'FINISH':
                    n.cmd = 0.0
                    if abs(v) < 0.03 and now - phase_t > 0.3:
                        phases.append((round(t, 2), 'STOPPED', round(s, 2)))
                        break
                if new != phase:
                    phase, phase_t, still_t = new, now, None
                    phases.append((round(t, 2), phase, round(s, 2)))
                    print(f'\n{t:6.2f} s  {phase}  s={s:.2f} m  v={v:+.2f}')
                # stall: commanding motion but not moving
                if n.cmd and abs(v) < 0.05 and now - phase_t > 1.0:
                    still_t = still_t or now
                    if now - still_t > 1.5:
                        phases.append((round(t, 2), 'STALL', round(s, 2)))
                        print(f'\nSTALL in {phase} at s={s:.2f} m')
                        break
                else:
                    still_t = None
                if t > a.timeout:
                    phases.append((round(t, 2), 'TIMEOUT', round(s, 2)))
                    break
                if now - n.drive_t > 1.0 or n.drive.get('state') != 'armed':
                    phases.append((round(t, 2), 'BASE_' + str(n.drive.get('state')), round(s, 2)))
                    print('\nbase not armed:', n.drive.get('reason'))
                    break
                dd = n.drive
                w.writerow([round(t, 3), phase, n.cmd, round(s, 3), round(v, 3), dd.get('throttle'), dd.get('steering'),
                            dd.get('heading'), dd.get('state'), dd.get('reason')])
                print(f'\r{phase:9s} s {s:6.2f} m  v {v:+.2f}  thr {dd.get("throttle")}  steer {dd.get("steering")}   ',
                      end='', flush=True)
                time.sleep(0.04)
        n.cmd = 0.0
        times = {p: t for t, p, _ in phases}
        summary = dict(file=f'{name}.csv', result=phases[-1][1], up_s=times.get('TOP'),
                       finish_s=times.get('FINISH'), top_s_m=max(s for _, _, s in phases), end_s_m=round(n.s, 2),
                       max_speed_mps=round(max_v, 2), phases=phases)
        Path(f'{name}.json').write_text(json.dumps(summary, indent=1))
        print('\nSUMMARY', json.dumps(summary))
        return 0
    except KeyboardInterrupt:
        print('\nCtrl+C')
        return 1
    finally:
        n.cmd = 0.0
        if armed:
            print('disarm:', *call_enable(n, False, timeout=1.0))
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
