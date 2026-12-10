#!/usr/bin/env python3
"""J9: send one navigation goal to the real car and watch it drive there. Works with either controller
(nav_car.launch.py controller:=simple or controller:=mppi), so the two can be compared on the same goals.

    # terminal 1: ros2 launch robot_bringup car.launch.py surface:=grass        (safety ON)
    # terminal 2: ros2 launch robot_bringup nav_car.launch.py                    (controller:=mppi for Nav2)
    python3 goal_test.py --forward 3                 # 3 m straight ahead of where the car is now
    python3 goal_test.py --forward 5 --left 2        # 5 m ahead, 2 m left, same heading
    python3 goal_test.py --forward 0 --left 0 --turn 180   # turn round on the spot's heading (needs room!)
    python3 goal_test.py --x 3 --y 0 --yaw 0         # absolute, field frame (map)

Arms the car (drive/enable), sends the goal, prints progress twice a second, disarms at the end. Ctrl+C cancels the
goal and disarms. Stops by itself after --timeout s. Writes ~/test_logs/goal_test_<time>.csv (pose, distance,
base-node throttle/steering/clear_ahead/reason, EKF speed). The simple follower also logs ~/test_logs/goal_follower_*.csv.

SUMMARY (J31, 2026-12-08) also gives: the follower's max_speed parameter (so the log says which run it was), the weave
(largest side-to-side distance from the straight start->goal line while driving, and its peak-to-peak), the peak EKF
speed, and how far the car stopped past the goal along the start->goal line (+ = overshoot, - = short).
"""
import argparse
import csv
import json
import math
import os
import sys
import time


def run_stats(start, goal, track, stop):
    """Pure (tested offline). start/goal/stop = (x, y); track = [(x, y, v_ekf), ...] sampled while driving.
    Returns dict: weave_m = max |offset| from the start->goal line, weave_pp_m = max - min offset (left +),
    peak_v = max |v_ekf| (None if no speed came in), past_m = stop distance beyond the goal along start->goal
    (None when start and goal coincide, e.g. a turn on the spot)."""
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    L = math.hypot(dx, dy)
    speeds = [abs(p[2]) for p in track if p[2] is not None]
    out = dict(weave_m=None, weave_pp_m=None, peak_v=max(speeds) if speeds else None, past_m=None)
    if L < 1e-6:
        return out
    ux, uy = dx / L, dy / L
    offs = [-(p[0] - start[0]) * uy + (p[1] - start[1]) * ux for p in track]
    if offs:
        out['weave_m'] = max(abs(o) for o in offs)
        out['weave_pp_m'] = max(offs) - min(offs)
    out['past_m'] = (stop[0] - start[0]) * ux + (stop[1] - start[1]) * uy - L
    return out


def fmt(v, spec='.2f'):
    return 'n/a' if v is None else format(v, spec)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--forward', type=float, help='m ahead of the current pose')
    ap.add_argument('--left', type=float, default=0.0, help='m left of the current pose')
    ap.add_argument('--turn', type=float, default=0.0, help='goal heading relative to now, deg (left +)')
    ap.add_argument('--x', type=float)
    ap.add_argument('--y', type=float)
    ap.add_argument('--yaw', type=float, default=None, help='absolute goal heading, deg (0 = +x)')
    ap.add_argument('--timeout', type=float, default=40.0)
    ap.add_argument('--no-arm', action='store_true', help='do not call drive/enable (already armed)')
    a = ap.parse_args()
    if (a.forward is None) == (a.x is None):
        ap.error('give either --forward (relative) or --x/--y (absolute)')

    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.time import Time
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rcl_interfaces.srv import GetParameters
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from tf2_ros import Buffer, TransformListener

    # Keep the ROS context alive on Ctrl+C (the dashboard's Stop): rclpy's own SIGINT handler shuts it down first,
    # so the disarm in `finally` raised 'context is invalid' and never ran (game_go, car 2026-12-09).
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Node('goal_test')
    tf = Buffer()
    TransformListener(tf, n)
    status, fstat, ekf = {}, {}, {}
    n.create_subscription(String, 'drive/status', lambda m: status.update(json.loads(m.data)), 10)
    n.create_subscription(String, 'goal_follower/status', lambda m: fstat.update(json.loads(m.data)), 10)
    n.create_subscription(Odometry, 'odometry/filtered', lambda m: ekf.update(v=m.twist.twist.linear.x), 10)
    act = ActionClient(n, NavigateToPose, 'navigate_to_pose')
    en = n.create_client(SetBool, 'drive/enable')

    def spin(s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.02)

    def pose():
        tr = tf.lookup_transform('map', 'base_link', Time())
        q, t = tr.transform.rotation, tr.transform.translation
        return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def enable(on):
        if a.no_arm:
            return True
        if not en.wait_for_service(timeout_sec=3):
            print('drive/enable not found: is car.launch.py running?')
            return False
        f = en.call_async(SetBool.Request(data=on))
        rclpy.spin_until_future_complete(n, f, timeout_sec=3)
        r = f.result()
        print('enable(%s):' % on, (r.success, r.message) if r else 'no reply')
        return bool(r and r.success)

    def follower_max_speed():
        """The simple follower's max_speed parameter, or None (controller:=mppi, or not answering)."""
        cli = n.create_client(GetParameters, '/goal_follower/get_parameters')
        if not cli.wait_for_service(timeout_sec=2):
            return None
        f = cli.call_async(GetParameters.Request(names=['max_speed']))
        rclpy.spin_until_future_complete(n, f, timeout_sec=2)
        r = f.result()
        pv = r.values[0] if r and r.values else None
        return pv.double_value if pv and pv.type == 3 else float(pv.integer_value) if pv and pv.type == 2 else None

    os.makedirs(os.path.expanduser('~/test_logs'), exist_ok=True)
    path = os.path.expanduser(time.strftime('~/test_logs/goal_test_%Y%m%d_%H%M%S.csv'))
    f_log = open(path, 'w', newline='')
    log = csv.writer(f_log)
    log.writerow(['t', 'x', 'y', 'yaw', 'd', 'throttle', 'steering', 'v', 'clear_ahead', 'reason', 'follower',
                  'v_ekf'])
    handle = None
    armed = False
    try:
        p0 = None
        end = time.monotonic() + 5
        while p0 is None and time.monotonic() < end:
            spin(0.1)
            try:
                p0 = pose()
            except Exception:
                pass
        if p0 is None:
            print('No map -> base_link TF: start car.launch.py (EKF) and nav_car.launch.py first.')
            return 1
        x0, y0, h0 = p0
        if a.forward is not None:
            gx = x0 + a.forward * math.cos(h0) - a.left * math.sin(h0)
            gy = y0 + a.forward * math.sin(h0) + a.left * math.cos(h0)
            gyaw = h0 + math.radians(a.turn)
        else:
            gx, gy = a.x, a.y if a.y is not None else 0.0
            gyaw = math.radians(a.yaw) if a.yaw is not None else math.atan2(gy - y0, gx - x0)
        print(f'now ({x0:.2f}, {y0:.2f}, {math.degrees(h0):.0f} deg) -> goal ({gx:.2f}, {gy:.2f}, '
              f'{math.degrees(gyaw):.0f} deg), {math.hypot(gx - x0, gy - y0):.2f} m away')
        max_speed = follower_max_speed()
        print('follower max_speed:', fmt(max_speed), 'm/s' if max_speed is not None else
              '(no /goal_follower: controller:=mppi?)')
        if not act.wait_for_server(timeout_sec=5):
            print('navigate_to_pose action server not up: is nav_car.launch.py running (and active)?')
            return 1
        if not enable(True):
            print('Could not arm:', status.get('state'), status.get('reason'))
            return 1
        armed = True
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = n.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = gx, gy
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
        fut = act.send_goal_async(g)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5)
        handle = fut.result()
        if not handle or not handle.accepted:
            print('goal rejected')
            return 1
        res = handle.get_result_async()
        t0 = time.monotonic()
        last_print = 0
        min_d = math.inf
        track = []
        while not res.done() and time.monotonic() - t0 < a.timeout:
            spin(0.05)
            try:
                x, y, yaw = pose()
            except Exception:
                continue
            d = math.hypot(gx - x, gy - y)
            min_d = min(min_d, d)
            track.append((x, y, ekf.get('v')))
            t = time.monotonic() - t0
            log.writerow([round(t, 2), round(x, 3), round(y, 3), round(yaw, 3), round(d, 3), status.get('throttle'),
                          status.get('steering'), status.get('v'), status.get('clear_ahead'), status.get('reason'),
                          fstat.get('state'), ekf.get('v')])
            if t - last_print >= 0.5:
                last_print = t
                print(f'{t:5.1f}s  d {d:5.2f} m  v {status.get("v")}  thr {status.get("throttle")}  '
                      f'clear {status.get("clear_ahead")}  {status.get("reason", "")}  {fstat.get("state", "")}')
        if res.done():
            st = res.result().status
            print('RESULT:', {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(st, st))
            handle = None
        else:
            print('RESULT: TIMEOUT after %.0f s' % a.timeout)
        spin(1.0)   # let it coast to a stop before measuring
        x, y, yaw = pose()
        fwd = (x - gx) * math.cos(gyaw) + (y - gy) * math.sin(gyaw)
        left = -(x - gx) * math.sin(gyaw) + (y - gy) * math.cos(gyaw)
        st = run_stats((x0, y0), (gx, gy), track, (x, y))
        print(f'SUMMARY max_speed {fmt(max_speed)} m/s goal ({gx:.2f},{gy:.2f}) EKF stop ({x:.2f},{y:.2f}) error {math.hypot(x - gx, y - gy):.2f} m '
              f'({fwd:+.2f} past, {left:+.2f} left), heading error {math.degrees(math.atan2(math.sin(yaw - gyaw), math.cos(yaw - gyaw))):+.0f} deg, '
              f'time {time.monotonic() - t0:.1f} s, closest {min_d:.2f} m, weave {fmt(st["weave_m"])} m '
              f'(p-p {fmt(st["weave_pp_m"])}), peak EKF speed {fmt(st["peak_v"])} m/s, past goal along the start->goal '
              f'line {fmt(st["past_m"], "+.2f")} m. Tape-measure the real stop vs the goal mark too.')
    except KeyboardInterrupt:
        print('Interrupted.')
    finally:
        if handle is not None:
            c = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(n, c, timeout_sec=2)
            print('goal canceled')
        if armed:
            enable(False)
        f_log.close()
        print('log', path)
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
