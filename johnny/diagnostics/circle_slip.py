#!/usr/bin/env python3
"""Event 3 juke check: does the car slide on a tight turn at speed? (Evader v8, EVADER_TUNING_LOG.md)

The car drives tight circles at one speed. The script compares the yaw rate the IMU measures with the yaw rate the
commanded radius needs (speed / radius). If the tyres hold, the two match. If the car slides (understeer), the IMU
yaw rate is lower and the real circle is bigger.

    (open grass, 3 m clear all round; car.launch.py running, safety ON)
    python3 circle_slip.py --speed 0.4 --name grass_040     # then 0.6, 0.8, 1.0, 1.2 ... one run each
    python3 circle_slip.py --speed 1.0 --left 0              # right-hand circles

Reported per run (after the first 1.5 s of speed-up): mean wheel speed, IMU yaw rate, the yaw rate the radius needs,
grip = IMU / needed (1.00 = no slide), real radius = wheel speed / IMU yaw rate, sideways acceleration in g.
Stop raising the speed once grip drops below ~0.9 or the car hops. Also check by eye: put a cone at the start
point; tyre marks or a phone video from above show whether the circle grows.

Caveat: if the driven wheels spin, the encoder speed reads high and grip reads low. Compare runs on the same
surface. Results go to johnny/test_logs/<date>_circle_slip/ with --name.
"""
import argparse
import json
import math
import os
import sys
import time


class YawRate:
    """Yaw rate from successive IMU orientations. base_node publishes only the heading (angular_velocity is marked
    unavailable, covariance -1), so the rate is the wrapped heading change over the message stamp difference."""

    def __init__(self, max_dt=0.5):
        self.prev = None
        self.max_dt = max_dt
        self.rate = None

    def update(self, t, qz, qw):
        yaw = 2.0 * math.atan2(qz, qw)
        if self.prev is not None:
            dt = t - self.prev[0]
            if 0 < dt <= self.max_dt:
                d = math.atan2(math.sin(yaw - self.prev[1]), math.cos(yaw - self.prev[1]))
                self.rate = d / dt
            elif dt > self.max_dt:
                self.rate = None
        if self.prev is None or t > self.prev[0]:
            self.prev = (t, yaw)
        return self.rate


def summarize(samples, radius, settle_s=1.5):
    """samples: [(t, wheel_speed_mps, imu_yaw_rate_rps)] from the run. Returns a dict, or None if too short."""
    if not samples:
        return None
    t0 = samples[0][0]
    use = [s for s in samples if s[0] - t0 >= settle_s]
    if len(use) < 10:
        return None
    v = sum(s[1] for s in use) / len(use)
    wz = sum(abs(s[2]) for s in use) / len(use)
    need = abs(v) / radius
    return dict(samples=len(use), speed_mps=round(v, 3), imu_yaw_rate_rps=round(wz, 3),
                needed_yaw_rate_rps=round(need, 3), grip=round(wz / need, 3) if need > 0 else None,
                real_radius_m=round(abs(v) / wz, 3) if wz > 1e-3 else None,
                lateral_g=round(abs(v) * wz / 9.81, 3))


def main():
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--speed', type=float, required=True, help='m/s, start at 0.4 and step up')
    ap.add_argument('--radius', type=float, default=0.45, help='commanded radius (car minimum 0.40)')
    ap.add_argument('--laps', type=float, default=2.0)
    ap.add_argument('--left', type=int, default=1, help='1 = left circles, 0 = right')
    ap.add_argument('--name', default=None, help='save the result as test_logs/<date>_circle_slip/<name>.json')
    a = ap.parse_args()
    if a.radius < 0.45:
        ap.error('radius must stay above the 0.40 m minimum turning radius (use >= 0.45)')
    if a.speed > 1.6:
        ap.error('speed above 1.6 m/s is past the measured top speed')
    duration = a.laps * 2 * math.pi * a.radius / a.speed + 1.5
    sign = 1.0 if a.left else -1.0

    rclpy.init()
    n = Node('circle_slip')
    data = dict(v=None, wz=None, samples=[])
    status = {}
    n.create_subscription(Odometry, 'wheel/odometry', lambda m: data.update(v=m.twist.twist.linear.x), 10)
    yaw_rate = YawRate()

    def on_imu(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        r = yaw_rate.update(t, m.orientation.z, m.orientation.w)
        if r is not None:
            data['wz'] = r
    n.create_subscription(Imu, 'imu/data', on_imu, 50)
    n.create_subscription(String, 'drive/status', lambda m: status.update(json.loads(m.data)), 10)
    pub = n.create_publisher(TwistStamped, 'cmd_vel', 10)
    cli = n.create_client(SetBool, 'drive/enable')

    def enable(on):
        if not cli.wait_for_service(timeout_sec=3):
            return False
        f = cli.call_async(SetBool.Request(data=on))
        rclpy.spin_until_future_complete(n, f, timeout_sec=3)
        return bool(f.result() and f.result().success)

    def send(v, wz):
        m = TwistStamped()
        m.header.stamp = n.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x, m.twist.angular.z = v, wz
        pub.publish(m)

    result = None
    try:
        end = time.monotonic() + 10      # ROS discovery on the busy Pi takes 0.5-2+ s; the turn rate needs 2 IMU msgs
        while (data['v'] is None or data['wz'] is None) and time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.1)
        if data['v'] is None or data['wz'] is None:
            missing = [name for name, k in (('/wheel/odometry', 'v'), ('/imu/data', 'wz')) if data[k] is None]
            print('No data from', ' and '.join(missing), 'in 10 s - is car.launch.py running?')
            return 1
        if not enable(True):
            print('Could not arm:', status)
            return 1
        t_start = time.monotonic()
        while time.monotonic() - t_start < duration:
            rclpy.spin_once(n, timeout_sec=0.02)
            send(a.speed, sign * a.speed / a.radius)
            data['samples'].append((time.monotonic() - t_start, data['v'], data['wz']))
        send(0.0, 0.0)
        result = summarize(data['samples'], a.radius)
        print('circle', dict(speed_cmd=a.speed, radius_cmd=a.radius, left=bool(a.left)), '->', result)
    except KeyboardInterrupt:
        print('Interrupted.')
    finally:
        send(0.0, 0.0)
        print('disarm:', enable(False))
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if result and a.name:
        folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'test_logs',
                              time.strftime('%Y-%m-%d') + '_circle_slip')
        os.makedirs(folder, exist_ok=True)
        with open(os.path.join(folder, a.name + '.json'), 'w') as f:
            json.dump(dict(speed_cmd=a.speed, radius_cmd=a.radius, left=bool(a.left), result=result,
                           samples=data['samples']), f)
        print('saved', os.path.normpath(os.path.join(folder, a.name + '.json')))
    return 0


if __name__ == '__main__':
    sys.exit(main())
