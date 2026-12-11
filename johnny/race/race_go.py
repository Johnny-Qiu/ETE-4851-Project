#!/usr/bin/env python3
"""Event 2 on the real car: live check, then arm -> /race/start -> log -> disarm. Ctrl+C disarms at any time.

Start first (Pi):
    NO_DASHBOARD=1 NO_LIDAR=1 bash ~/ETE-4851-Project/johnny/start_all.sh        # cameras only
    ros2 launch robot_bringup race_car.launch.py course_length_m:=28.84 speed_fraction:=0.25
Then (second terminal, ROS + ros2_ws/install sourced):
    python3 ~/ETE-4851-Project/johnny/race/race_go.py --check     # never arms: live lane/tape/odometry readout
    python3 ~/ETE-4851-Project/johnny/race/race_go.py             # one race run

--check is also the push test: push the car up the lane by hand and watch confidence, offset, width, tape
distance and the odometry distance (should read the course length at the turnaround tape).
Logs: ~/test_logs/race_<time>.csv (25 Hz) + .json summary. Paste the summary to Claude.
"""
import argparse
import csv
import json
import math
import threading
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

FIELDS = ['t', 'race_state', 'race_reason', 'estimated_s_m', 'front_tape_m', 'rear_tape_m', 'turn_crossed',
          'drive_state', 'throttle', 'steering', 'v', 'odom_s_m',
          'f_conf', 'f_off', 'f_head', 'f_width', 'f_tape', 'r_conf', 'r_off', 'r_head', 'r_width', 'r_tape',
          'yaw', 'lane_y', 'lane_psi', 'lane_sigma_y', 'lane_accepted', 'lane_rejected']
LANE_KEYS = FIELDS[-5:]


class Race(Node):
    def __init__(self):
        super().__init__('race_go')
        self.lane = {}          # camera -> (receipt time, dict)
        self.lane_times = {'front': [], 'rear': []}
        self.drive = {}
        self.drive_time = 0.0
        self.race = {}
        self.race_time = 0.0
        self.odom_s = 0.0       # signed distance along the car's x from wheel odometry
        self.odom_last = None
        self.v = 0.0
        self.yaw = None         # /imu/data heading as ROS CCW yaw, rad
        self.imu_time = None; self.imu_nonzero_time = None; self.imu_min = None; self.imu_max = None
        self.create_subscription(String, 'race/lane', self.on_lane, 50)
        self.create_subscription(String, 'drive/status', self.on_drive, 10)
        self.create_subscription(String, 'race/status', self.on_race, 10)
        self.create_subscription(Odometry, 'wheel/odometry', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu/data', self.on_imu, qos_profile_sensor_data)
        self.enable = self.create_client(SetBool, 'drive/enable')
        self.start = self.create_client(Trigger, 'race/start')
        self.reset = self.create_client(Trigger, 'race/reset')

    def on_lane(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        cam = d.get('camera')
        if cam in self.lane_times:
            now = time.monotonic()
            self.lane[cam] = (now, d)
            ts = self.lane_times[cam]
            ts.append(now)
            while ts and now - ts[0] > 2.0:
                ts.pop(0)

    def on_drive(self, msg):
        self.drive = json.loads(msg.data)
        self.drive_time = time.monotonic()

    def on_race(self, msg):
        self.race = json.loads(msg.data)
        self.race_time = time.monotonic()

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v = msg.twist.twist.linear.x
        if self.odom_last is not None and 0 < t - self.odom_last[0] < 0.5:
            self.odom_s += 0.5 * (v + self.odom_last[1]) * (t - self.odom_last[0])
        self.odom_last = (t, v)
        self.v = v

    def on_imu(self, msg):
        q = msg.orientation
        self.yaw = 2 * math.atan2(q.z, q.w)
        now = time.monotonic()
        self.imu_time = now
        if self.yaw != 0.0:
            self.imu_nonzero_time = now
        self.imu_min = self.yaw if self.imu_min is None else min(self.imu_min, self.yaw)
        self.imu_max = self.yaw if self.imu_max is None else max(self.imu_max, self.yaw)

    def imu_state(self):
        """'OK' | 'NO IMU' | 'STUCK' (2026-12-10: a stuck BNO055 sent exactly 0.0 heading with VALID=1 after the
        board was opened/closed repeatedly; the car then spiralled off the lane. Full power-cycle fixed it)."""
        now = time.monotonic()
        if getattr(self, 'imu_time', None) is None or now - self.imu_time > 0.5:
            return 'NO IMU'
        if self.yaw == 0.0 and now - (getattr(self, 'imu_nonzero_time', None) or -1e9) > 2.0:
            return 'STUCK'
        return 'OK'

    def rate(self, cam):
        ts = self.lane_times[cam]
        return (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else 0.0

    def lane_row(self, cam):
        got = self.lane.get(cam)
        if not got or time.monotonic() - got[0] > 0.3:
            return [None] * 5
        d = got[1]
        return [d.get('confidence'), d.get('lateral_offset_m'), d.get('heading_err_rad'), d.get('lane_width_m'),
                d.get('tape_distance_m')]

    def row(self, t0):
        r, d = self.race, self.drive
        return [round(time.monotonic() - t0, 3), r.get('state'), r.get('reason'), r.get('estimated_s_m'),
                r.get('front_tape_m'), r.get('rear_tape_m'), r.get('turn_crossed'), d.get('state'),
                d.get('throttle'), d.get('steering'), round(self.v, 3), round(self.odom_s, 3)] + \
            self.lane_row('front') + self.lane_row('rear') +             [None if self.yaw is None else round(self.yaw, 4)] + [r.get(k) for k in LANE_KEYS]


def call(client, req, timeout=3.0):
    if not client.wait_for_service(timeout_sec=timeout):
        return False, f'{client.srv_name} not available - is race_car.launch.py running?'
    fut = client.call_async(req)
    end = time.monotonic() + timeout
    while not fut.done() and time.monotonic() < end:
        time.sleep(0.02)
    r = fut.result()
    return (r.success, r.message) if r else (False, 'no reply')


def fmt(x, n=2):
    return '  -  ' if x is None else (f'{x:+.{n}f}' if isinstance(x, float) else str(x))


def show(n):
    f, r = n.lane_row('front'), n.lane_row('rear')
    race = n.race.get('state') if time.monotonic() - n.race_time < 0.5 else 'NO /race/status'
    drv = n.drive.get('state') if time.monotonic() - n.drive_time < 1.0 else 'NO /drive/status'
    lane = ''
    if n.race.get('lane_filter') and n.race.get('lane_y') is not None:
        lane = (f" | lane y {n.race['lane_y']:+.2f}+/-{n.race['lane_sigma_y']:.2f} m"
                f" ok{n.race.get('lane_accepted')} rej{n.race.get('lane_rejected')}")
    return (f"F {n.rate('front'):4.1f}Hz c{fmt(f[0])} off{fmt(f[1])} hd{fmt(f[2])} w{fmt(f[3])} tape{fmt(f[4])} | "
            f"R {n.rate('rear'):4.1f}Hz c{fmt(r[0])} off{fmt(r[1])} w{fmt(r[3])} tape{fmt(r[4])} | "
            f"odom {n.odom_s:6.2f} m v{n.v:+.2f} | {imu_text(n)} | race {race} drive {drv}{lane}")


def imu_text(n):
    st = n.imu_state()
    if st != 'OK':
        return f'IMU {st}' + (' (power-cycle the board: battery + USB off 10 s)' if st == 'STUCK' else '')
    span = math.degrees(n.imu_max - n.imu_min) if n.imu_min is not None else 0.
    return f'IMU {math.degrees(n.yaw):+6.1f} deg (moved {span:4.1f} deg)'


def ask(q):
    try:
        return input(q + ' [y/n] ').strip().lower().startswith('y')
    except EOFError:
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true', help='live readout only, never arms')
    ap.add_argument('--timeout', type=float, default=90.0, help='disarm after this many seconds')
    a = ap.parse_args()
    # Keep the ROS context alive on Ctrl+C (the dashboard's Stop): rclpy's own SIGINT handler shuts it down first,
    # so the disarm in `finally` raised 'context is invalid' and never ran (game_go, car 2026-12-09).
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Race()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    logs = Path.home() / 'test_logs'
    logs.mkdir(exist_ok=True)
    name = logs / time.strftime('race_%Y%m%d_%H%M%S')
    # ROS discovery on the loaded Pi can take several seconds (a fixed 1.5 s wait failed on 2026-12-08).
    end = time.monotonic() + 10.0
    while time.monotonic() < end and (time.monotonic() - n.drive_time > 1.0 or time.monotonic() - n.race_time > .5
                                      or n.lane_row('front')[0] is None or n.lane_row('rear')[0] is None):
        time.sleep(0.1)
    armed = False
    try:
        if a.check:
            print('Live check (Ctrl+C to stop). Odometry distance resets now. Turn the car a few degrees by hand: the IMU number must move.')
            n.odom_s = 0.0
            with open(f'{name}_check.csv', 'w', newline='') as fh:
                w = csv.writer(fh)
                w.writerow(FIELDS)
                t0, last = time.monotonic(), 0.0
                while True:
                    w.writerow(n.row(t0))
                    if time.monotonic() - last > 0.25:
                        print('\r' + show(n), end='', flush=True)
                        last = time.monotonic()
                    time.sleep(0.04)
        # ---- one race run ----
        print(show(n))
        if time.monotonic() - n.drive_time > 1.0 or n.drive.get('fw') != '9':
            print('No FW9 /drive/status - start race_car.launch.py (dashboard stopped).')
            return 1
        if time.monotonic() - n.race_time > .5:
            print('No fresh /race/status - start race_car.launch.py.')
            return 1
        if n.race.get('state') != 'IDLE':
            ok, msg = call(n.reset, Trigger.Request())
            print('race reset:', ok, msg)
            time.sleep(0.3)
        f = n.lane_row('front')
        heading_fallback = n.race.get('heading_fallback') is True
        lane_ready = f[0] is not None and f[0] >= .5
        if not lane_ready and not heading_fallback:
            print('Front lane not seen with confidence >= 0.5 - fix the camera/lane first (run --check).')
            return 1
        lane_filter = n.race.get('lane_filter') is True
        if n.imu_state() != 'OK':
            print(f'{imu_text(n)} - not arming: the race steering needs the IMU heading. Turn the car a few degrees by '
                  f'hand in --check and watch the IMU number move.')
            return 1
        if lane_filter and n.drive.get('heading_hold') is not False:
            print('Lane filter mode needs the base heading hold OFF - relaunch with lane_filter:=true.')
            return 1
        if lane_filter:
            print('Lane filter: steering to the lane centre from wheels + IMU + both cameras.')
        elif heading_fallback and n.drive.get('heading_hold_blend') is not True:
            print('Heading fallback requires the updated base with blended heading hold enabled.')
            return 1
        elif heading_fallback:
            print('Heading hold and wheel distance are primary. Camera steering is optional.')
        if not ask(f'Car staged behind the start line, lane clear, someone ready to Ctrl+C? '
                   f'(front conf {fmt(f[0])}, offset {fmt(f[1])} m, width {fmt(f[3])} m)'):
            return 1
        ok, msg = call(n.enable, SetBool.Request(data=True))
        print('arm:', ok, msg)
        end = time.monotonic() + 2.0
        while n.drive.get('state') != 'armed' and time.monotonic() < end:
            time.sleep(0.02)
        if n.drive.get('state') != 'armed':
            print('Did not arm:', n.drive)
            return 1
        armed = True
        time.sleep(0.5)
        n.odom_s = 0.0
        ok, msg = call(n.start, Trigger.Request())
        print('start:', ok, msg)
        if not ok:
            return 1
        t0 = time.monotonic()
        states, max_off, max_v, last = [], 0.0, 0.0, 0.0
        with open(f'{name}.csv', 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(FIELDS)
            while time.monotonic() - t0 < a.timeout:
                row = n.row(t0)
                w.writerow(row)
                s = n.race.get('state')
                if s and (not states or states[-1][1] != s):
                    states.append((row[0], s, n.race.get('reason')))
                    print(f'\n{row[0]:6.2f} s  {s}  {n.race.get("reason")}')
                cam = 'rear' if s in ('RETURN', 'FINISH') else 'front'
                off = n.lane_row(cam)[1]
                if off is not None:
                    max_off = max(max_off, abs(off))
                max_v = max(max_v, abs(n.v))
                if time.monotonic() - last > 0.25:
                    print('\r' + show(n), end='', flush=True)
                    last = time.monotonic()
                if s in ('DONE', 'FAULT'):
                    break
                if time.monotonic() - n.race_time > 1.0 or time.monotonic() - n.drive_time > 1.5:
                    print('\nRace or drive status lost.')
                    break
                if n.drive.get('state') != 'armed' and time.monotonic() - n.drive_time < 1.0:
                    print('\nbase no longer armed:', n.drive.get('reason'))
                    break
                time.sleep(0.04)
        summary = dict(file=f'{name}.csv', result=n.race.get('state'), finish_s=n.race.get('finish_s'),
                       turn_crossed=n.race.get('turn_crossed'), rejected_tapes=n.race.get('rejected_tapes'),
                       max_lane_offset_m=round(max_off, 3), max_speed_mps=round(max_v, 2),
                       odom_end_m=round(n.odom_s, 2), states=states)
        Path(f'{name}.json').write_text(json.dumps(summary, indent=1))
        print('\nSUMMARY', json.dumps(summary))
        return 0
    except KeyboardInterrupt:
        print('\nCtrl+C')
        return 1
    finally:
        if armed or not a.check:
            ok, msg = call(n.enable, SetBool.Request(data=False), timeout=1.0)
            print('disarm:', ok, msg)
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
