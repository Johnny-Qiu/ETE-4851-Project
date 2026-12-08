#!/usr/bin/env python3
"""J10 helper: the car drives a rounded square by itself using ONLY the EKF (/odometry/filtered), so wherever it
stops is where the EKF believes the start is. Tape-measure how far it actually is from the start mark = EKF error.

    (car on the start mark, nose along the first side; car.launch.py running, safety ON)
    python3 ekf_square.py --name pavement_1        # terminal 2: records + prints the numbers
    python3 square_drive.py --side 2.0             # terminal 3: arms, drives, disarms

Path: `side` straight, then a 90 deg LEFT arc of radius `radius`, four times; the arcs replace the square's corners,
so the ideal path closes exactly on the start pose. Straights hold the EKF heading (P control). Stops: done,
--max-seconds, Ctrl+C (always disarms). The LiDAR safety reflex in the base node still applies.

Grass tuning (2026-12-07, J10 grass_2: wheels stalled 10-30 deg into every corner at 0.72 m/s, one 20 deg overshoot):
--arc-speed drives the corners faster than the straights (same radius, so same steering angle, more throttle);
StallBoost raises the command while the EKF says the car is not moving; corners end --arc-lead-s early to allow
for steering lag (grass_3 measured ~0.36 s: 0.15 s lead + heading gain 1.5 overshot 15-20 deg then wiggled;
now 0.35 s lead + gain 1.0). Every tick (command, boost, base-node throttle/reason/clear_ahead) goes to
~/test_logs/square_drive_<time>.csv.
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

    def __init__(self, side=2.0, radius=0.6, speed=0.4, k_heading=1.5, k_cross=1.0, arc_speed=None,
                 arc_lead_s=0.0):
        self.side, self.radius, self.speed = side, radius, speed
        self.arc_speed = arc_speed or speed
        self.arc_lead_s = arc_lead_s
        self.k_heading, self.k_cross = k_heading, k_cross
        self.leg = 0          # 0..3
        self.phase = 'straight'
        self.start = None     # pose where the current segment started
        self.heading = None   # target heading of the current straight
        self.abort = None     # reason, once the plan gave up (IMU sign wrong / car way off course)

    def step(self, x, y, yaw):
        if self.leg >= 4 or self.abort:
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
            err = wrap(self.heading - yaw)
            if abs(err) > math.radians(75):
                self.abort = 'heading %+.0f deg off on straight %d (IMU yaw sign wrong?)' % (math.degrees(err), self.leg)
                return 0.0, 0.0, True
            wz = self.k_heading * err - self.k_cross * cross
            return self.speed, max(-1.0, min(1.0, wz)), False
        turned = wrap(yaw - syaw)
        # End early by the turn made during the steering lag; the straight's heading P control finishes it.
        lead = min(math.radians(40), self.arc_lead_s * self.arc_speed / self.radius)
        if turned < -math.radians(30):
            self.abort = 'corner %d turned %.0f deg RIGHT while commanding left (IMU yaw sign wrong?)' % (
                self.leg, -math.degrees(turned))
            return 0.0, 0.0, True
        if turned >= math.radians(90) - lead:
            self.leg += 1
            self.heading = wrap(self.heading + math.pi / 2)
            self.phase, self.start = 'straight', (x, y, yaw)
            return self.step(x, y, yaw)
        return self.arc_speed, self.arc_speed / self.radius, False


class StallBoost:
    """Pure logic. Adds speed while the car is commanded to move but the EKF says it is not (grass + 4WS scrub
    in corners). Boost grows by `step` m/s every `every_s` while stalled, decays at `decay` m/s per s once moving.
    Curvature is kept by scaling wz with the speed (caller)."""

    def __init__(self, step=0.15, every_s=0.4, window_s=0.5, still_m=0.03, decay=1.0, max_speed=1.3):
        self.step, self.every_s, self.window_s, self.still_m = step, every_s, window_s, still_m
        self.decay, self.max_speed = decay, max_speed
        self.boost = 0.0
        self.hist = []        # (t, x, y)
        self.last_raise = None
        self.moving_since = None  # time v_cmd became > 0

    def update(self, t, x, y, v_cmd):
        if v_cmd <= 0:
            self.boost, self.hist, self.moving_since = 0.0, [], None
            return v_cmd
        if self.moving_since is None:
            self.moving_since = t
        self.hist.append((t, x, y))
        while len(self.hist) > 1 and t - self.hist[1][0] >= self.window_s:
            self.hist.pop(0)
        t0, x0, y0 = self.hist[0]
        full = t - t0 >= self.window_s * 0.9 and t - self.moving_since >= self.window_s + 0.3
        moved = math.hypot(x - x0, y - y0)
        if full and moved < self.still_m:
            if self.last_raise is None or t - self.last_raise >= self.every_s:
                self.boost += self.step
                self.last_raise = t
        elif full and self.boost > 0:
            dt = t - self.hist[-2][0] if len(self.hist) > 1 else 0.0
            self.boost = max(0.0, self.boost - self.decay * dt)
        self.boost = min(self.boost, max(0.0, self.max_speed - v_cmd))
        return v_cmd + self.boost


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
    ap.add_argument('--arc-speed', type=float, default=None,
                    help='corner speed, m/s (default max(speed, 1.0): ~66 %% throttle on grass)')
    ap.add_argument('--arc-lead-s', type=float, default=0.35,
                    help='end corners this many seconds early: grass_3 kept turning ~0.36 s after the corner ended')
    ap.add_argument('--k-heading', type=float, default=1.0,
                    help='straight heading gain (1.5 wiggled with the ~0.36 s steering lag on grass_3)')
    ap.add_argument('--max-boost-speed', type=float, default=1.3, help='stall boost ceiling, m/s (0 = no boost)')
    ap.add_argument('--max-seconds', type=float, default=60)
    a = ap.parse_args()
    if a.radius < 0.45:
        ap.error('radius must stay above the 0.40 m minimum turning radius (use >= 0.45)')
    arc_speed = a.arc_speed if a.arc_speed is not None else max(a.speed, 1.0)
    plan = SquarePlan(a.side, a.radius, a.speed, arc_speed=arc_speed, arc_lead_s=a.arc_lead_s, k_heading=a.k_heading)
    boost = StallBoost(max_speed=a.max_boost_speed) if a.max_boost_speed > 0 else None
    print(f'side {a.side} m, radius {a.radius} m, straights {a.speed} m/s, corners {arc_speed} m/s, '
          f'stall boost up to {a.max_boost_speed} m/s')
    import csv
    import os
    os.makedirs(os.path.expanduser('~/test_logs'), exist_ok=True)
    log_path = os.path.expanduser(time.strftime('~/test_logs/square_drive_%Y%m%d_%H%M%S.csv'))
    log_f = open(log_path, 'w', newline='')
    log = csv.writer(log_f)
    log.writerow(['t', 'leg', 'phase', 'v_plan', 'v_cmd', 'wz_cmd', 'boost', 'x', 'y', 'yaw',
                  'throttle', 'steering', 'v_meas', 'clear_ahead', 'state', 'reason'])
    safety_ticks = stall_raises = 0
    max_boost = 0.0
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
            print('drive/enable service not found')
            return False
        f = cli.call_async(SetBool.Request(data=on))
        rclpy.spin_until_future_complete(n, f, timeout_sec=3)
        r = f.result()
        print('enable(%s):' % on, (r.success, r.message) if r else 'no reply within 3 s')
        return bool(r and r.success)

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
        t0 = time.monotonic()
        start_pose = pose['p']
        t_end = t0 + a.max_seconds
        done = False
        while not done and time.monotonic() < t_end:
            rclpy.spin_once(n, timeout_sec=0.04)
            now = time.monotonic()
            if now - pose['t'] > 0.3:
                print('EKF stopped publishing - stopping.')
                break
            x, y, yaw = pose['p']
            v, wz, done = plan.step(x, y, yaw)
            v_out, wz_out = v, wz
            if boost and not done:
                before = boost.boost
                v_out = boost.update(now, x, y, v)
                if boost.boost > before:
                    stall_raises += 1
                    print(f'  stalled ({plan.phase}, leg {plan.leg}): boosting to {v_out:.2f} m/s')
                max_boost = max(max_boost, boost.boost)
                if v > 0:
                    wz_out = wz * v_out / v      # same curvature at the boosted speed
            send(v_out, wz_out)
            reason = str(status.get('reason', ''))
            safety_ticks += reason.startswith('Safety')
            log.writerow([round(now - t0, 3), plan.leg, plan.phase, round(v, 3), round(v_out, 3), round(wz_out, 3),
                          round(boost.boost if boost else 0.0, 3), round(x, 4), round(y, 4), round(yaw, 4),
                          status.get('throttle'), status.get('steering'), status.get('v'),
                          status.get('clear_ahead'), status.get('state'), reason])
        send(0.0, 0.0)
        if plan.abort:
            print('ABORTED:', plan.abort)
        print('Square finished.' if done and not plan.abort else 'Stopped before the square was finished.',
              'EKF pose now', tuple(round(c, 3) for c in pose['p']))
        # Where the EKF believes the car stopped, in the start mark's frame: compare with the tape measure.
        sx, sy, syaw = start_pose
        ex, ey, eyaw = pose['p']
        fwd = (ex - sx) * math.cos(syaw) + (ey - sy) * math.sin(syaw)
        left = -(ex - sx) * math.sin(syaw) + (ey - sy) * math.cos(syaw)
        print(f'EKF thinks the car stopped {fwd:+.3f} m ({fwd / 0.0254:+.1f} in) forward and {left:+.3f} m '
              f'({left / 0.0254:+.1f} in) left of the start, heading {math.degrees(wrap(eyaw - syaw)):+.1f} deg. '
              'EKF error = tape measure minus these.')
    except KeyboardInterrupt:
        print('Interrupted.')
    finally:
        send(0.0, 0.0)
        print('disarm:', enable(False))
        log_f.close()
        print(f'log {log_path}: stall boosts {stall_raises}, max boost {max_boost:.2f} m/s, '
              f'ticks slowed by LiDAR safety {safety_ticks}')
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
