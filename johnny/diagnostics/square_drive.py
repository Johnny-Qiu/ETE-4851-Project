#!/usr/bin/env python3
"""J10 helper: the car drives a rounded square by itself using ONLY the EKF (/odometry/filtered), so wherever it
stops is where the EKF believes the start is. Tape-measure how far it actually is from the start mark = EKF error.

    (car on the start mark, nose along the first side; car.launch.py running, safety ON)
    python3 ekf_square.py --name pavement_1        # terminal 2: records + prints the numbers
    python3 square_drive.py --side 2.0             # terminal 3: arms, drives, disarms

Path: `side` straight, then a 90 deg LEFT arc of radius `radius`, four times; the arcs replace the square's corners,
so the ideal path closes exactly on the start pose. Straights hold the EKF heading (P control). Stops: done,
--max-seconds, Ctrl+C (always disarms). The LiDAR safety reflex in the base node still applies.
"""
import argparse
import json
import math
import sys
import time


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class SquarePlan:
    """Pure logic. step(x, y, yaw) -> (v, wz, done). Pose is the EKF pose (odom frame)."""

    def __init__(self, side=2.0, radius=0.6, speed=0.4, k_heading=1.5, k_cross=1.0):
        self.side, self.radius, self.speed = side, radius, speed
        self.k_heading, self.k_cross = k_heading, k_cross
        self.leg = 0          # 0..3
        self.phase = 'straight'
        self.start = None     # pose where the current segment started
        self.heading = None   # target heading of the current straight

    def step(self, x, y, yaw):
        if self.leg >= 4:
            return 0.0, 0.0, True
        if self.start is None:
            self.start = (x, y, yaw)
            if self.heading is None:
                self.heading = yaw
        sx, sy, syaw = self.start
        if self.phase == 'straight':
            along = (x - sx) * math.cos(self.heading) + (y - sy) * math.sin(self.heading)
            cross = -(x - sx) * math.sin(self.heading) + (y - sy) * math.cos(self.heading)
            if along >= self.side:
                self.phase, self.start = 'arc', (x, y, yaw)
                return self.step(x, y, yaw)
            wz = self.k_heading * wrap(self.heading - yaw) - self.k_cross * cross
            return self.speed, max(-1.0, min(1.0, wz)), False
        turned = wrap(yaw - syaw)
        if turned >= math.radians(90) or turned < -math.radians(30):
            self.leg += 1
            self.heading = wrap(self.heading + math.pi / 2)
            self.phase, self.start = 'straight', (x, y, yaw)
            return self.step(x, y, yaw)
        return self.speed, self.speed / self.radius, False


def main():
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--side', type=float, default=2.0)
    ap.add_argument('--radius', type=float, default=0.6, help='corner radius (car minimum 0.40)')
    ap.add_argument('--speed', type=float, default=0.4)
    ap.add_argument('--max-seconds', type=float, default=60)
    a = ap.parse_args()
    if a.radius < 0.45:
        ap.error('radius must stay above the 0.40 m minimum turning radius (use >= 0.45)')
    plan = SquarePlan(a.side, a.radius, a.speed)
    rclpy.init()
    n = Node('square_drive')
    pose, status = {}, {}

    def on_odom(m):
        q = m.pose.pose.orientation
        pose['p'] = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        pose['t'] = time.monotonic()
    n.create_subscription(Odometry, 'odometry/filtered', on_odom, 10)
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

    try:
        end = time.monotonic() + 3
        while 'p' not in pose and time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.1)
        if 'p' not in pose:
            print('No /odometry/filtered - start car.launch.py first.')
            return 1
        if not enable(True):
            print('Could not arm:', status)
            return 1
        t_end = time.monotonic() + a.max_seconds
        done = False
        while not done and time.monotonic() < t_end:
            rclpy.spin_once(n, timeout_sec=0.04)
            if time.monotonic() - pose['t'] > 0.3:
                print('EKF stopped publishing - stopping.')
                break
            v, wz, done = plan.step(*pose['p'])
            send(v, wz)
        send(0.0, 0.0)
        print('Square finished.' if done else 'Stopped before the square was finished.',
              'EKF pose now', tuple(round(c, 3) for c in pose['p']))
    except KeyboardInterrupt:
        print('Interrupted.')
    finally:
        send(0.0, 0.0)
        print('disarm:', enable(False))
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
