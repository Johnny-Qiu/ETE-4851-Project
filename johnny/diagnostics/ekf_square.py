#!/usr/bin/env python3
"""J10: EKF square drive. Records /odometry/filtered, /wheel/odometry and /imu/data while you drive a taped square
back to the start mark, then reports how far each estimate thinks the car ended from where it started.

    python3 ekf_square.py --name pavement_1        # Ctrl+C when the car is back on the start mark
Needs car.launch.py (base node + EKF) running. Writes ~/test_logs/ekf_square_<name>.csv.

The car physically ends on the start mark, so the ideal answer is "0 m, 0 deg" (or the yaw you finish at).
Reported: path length, EKF and wheel-only end-point error (m and % of the path), EKF/wheel/IMU heading change.
Rule of thumb for passing: EKF end error < 3 % of the path on pavement, < 5 % on grass.
"""
import argparse
import csv
import math
import time
from pathlib import Path


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def unwrap_total(yaws):
    total = 0.0
    for a, b in zip(yaws, yaws[1:]):
        total += math.atan2(math.sin(b - a), math.cos(b - a))
    return total


def summarize(ekf, wheel, imu_yaws):
    """ekf / wheel: [(x, y, yaw)]; imu_yaws: [yaw]. Returns a dict of the J10 numbers."""
    def closure(samples):
        if len(samples) < 2:
            return None
        (x0, y0, _), (x1, y1, _) = samples[0], samples[-1]
        return math.hypot(x1 - x0, y1 - y0)
    path = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(ekf, ekf[1:]))
    e, w = closure(ekf), closure(wheel)
    return dict(path_m=round(path, 3),
                ekf_end_error_m=None if e is None else round(e, 3),
                ekf_end_error_pct=None if e is None or path == 0 else round(100 * e / path, 2),
                wheel_end_error_m=None if w is None else round(w, 3),
                ekf_turn_deg=round(math.degrees(unwrap_total([s[2] for s in ekf])), 1),
                wheel_turn_deg=round(math.degrees(unwrap_total([s[2] for s in wheel])), 1),
                imu_turn_deg=round(math.degrees(unwrap_total(imu_yaws)), 1))


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import Imu

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--name', required=True)
    ap.add_argument('--seconds', type=float, default=600)
    a = ap.parse_args()
    out = Path.home() / 'test_logs' / f'ekf_square_{a.name}.csv'
    out.parent.mkdir(exist_ok=True)
    if out.exists():
        raise SystemExit(f'{out} exists; pick another --name')
    data = dict(ekf=[], wheel=[], imu=[])
    rclpy.init()
    n = Node('ekf_square')
    f = open(out, 'w', newline='')
    w = csv.writer(f)
    w.writerow(['t', 'source', 'x', 'y', 'yaw'])
    t0 = time.monotonic()

    def odo(key):
        def cb(m):
            s = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
            data[key].append(s)
            w.writerow([round(time.monotonic() - t0, 3), key, *(round(v, 4) for v in s)])
        return cb
    n.create_subscription(Odometry, 'odometry/filtered', odo('ekf'), 50)
    n.create_subscription(Odometry, 'wheel/odometry', odo('wheel'), 50)
    n.create_subscription(Imu, 'imu/data', lambda m: data['imu'].append(yaw_of(m.orientation)), 50)
    print(f'Recording to {out}. Drive the square, stop on the start mark, then Ctrl+C.', flush=True)
    try:
        end = time.monotonic() + a.seconds
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    f.close()
    r = summarize(data['ekf'], data['wheel'], data['imu'])
    print('J10 RESULT', r, flush=True)
    if not data['ekf']:
        print('No /odometry/filtered received - is car.launch.py running?')
    n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
