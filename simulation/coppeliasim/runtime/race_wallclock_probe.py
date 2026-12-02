"""Installed-launch test without /clock, simulator, base, or arming.

Run only in the isolated AGV-Lyrical localhost ROS domain.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rcl_interfaces.srv import GetParameters

ROOT = Path(__file__).resolve().parents[3]


def main():
    p = argparse.ArgumentParser(); p.add_argument('--output', required=True); a = p.parse_args()
    if os.environ.get('WSL_DISTRO_NAME') != 'AGV-Lyrical' or os.environ.get('ROS_DOMAIN_ID') != '117':
        raise RuntimeError('Use dedicated AGV-Lyrical ROS_DOMAIN_ID=117')
    output = Path(a.output); output.mkdir(parents=True, exist_ok=True)
    rclpy.init(); node = Node('race_wallclock_probe'); commands = []; statuses = []
    node.create_subscription(TwistStamped, '/cmd_vel', lambda m: commands.append((time.monotonic(), m.twist.linear.x, m.twist.angular.z)), 10)
    node.create_subscription(String, '/race/status', lambda m: statuses.append(json.loads(m.data)), 10)
    lane = node.create_publisher(String, '/race/lane', 10); wheel = node.create_publisher(Odometry, '/wheel/odometry', 10)
    start = node.create_client(Trigger, '/race/start'); reset = node.create_client(Trigger, '/race/reset')
    parameters = node.create_client(GetParameters, '/race_runner/get_parameters')
    def spin(duration, feed=False, wheels=True):
        until = time.monotonic()+duration
        while time.monotonic() < until:
            stamp = node.get_clock().now()
            if wheels:
                msg = Odometry(); msg.header.stamp = stamp.to_msg(); wheel.publish(msg)
            if feed:
                lane.publish(String(data=json.dumps(dict(stamp=stamp.nanoseconds*1e-9, camera='front', lateral_offset_m=.1,
                    heading_err_rad=0., lane_width_m=1.524, confidence=1., tape_distance_m=None))))
            rclpy.spin_once(node, timeout_sec=.02)
            time.sleep(.01)
    def service(client):
        future = client.call_async(Trigger.Request()); deadline = time.monotonic()+3
        while not future.done() and time.monotonic() < deadline: rclpy.spin_once(node, timeout_sec=.02)
        if not future.done(): raise RuntimeError('service timeout')
        return future.result()
    child = None; log = (output/'runner.log').open('w'); result = dict(success=False)
    try:
        child = subprocess.Popen(['ros2', 'launch', 'robot_navigation', 'race.launch.py',
            f'geometry_file:={ROOT}/johnny/config/robot_geometry.json', f'camera_geometry_file:={ROOT}/johnny/config/camera_geometry.json',
            f'camera_mounts_file:={ROOT}/simulation/coppeliasim/config/camera_mounts.json', 'course_length_m:=6.0'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        spin(3.)
        if not start.service_is_ready(): raise RuntimeError('launch unavailable')
        checks = dict(idle_no_motion=bool(commands) and all(v == w == 0 for _, v, w in commands))
        checks['missing_lane_rejects_start'] = not service(start).success
        spin(.4, True)
        checks['explicit_start'] = service(start).success
        mark = len(commands); spin(.4, True)
        checks['wall_clock_drives_without_clock'] = any(v > 1 and w < 0 for _, v, w in commands[mark:])
        lost = time.monotonic(); spin(.5)
        checks['lane_loss_zero_straight'] = all(v == w == 0 for t, v, w in commands if t > lost+.28)
        mark = len(commands); spin(.3, True)
        checks['fresh_lane_resumes'] = any(v > 1 for _, v, w in commands[mark:])
        # A live camera cannot extend a lost wheel lease.
        lost = time.monotonic(); spin(.5, True, False)
        checks['wheel_loss_zero_straight'] = all(v == w == 0 for t, v, w in commands if t > lost+.28)
        checks['explicit_reset'] = service(reset).success
        mark = len(commands); spin(.3, True)
        checks['reset_revokes_start'] = all(v == w == 0 for _, v, w in commands[mark:])
        req = GetParameters.Request(); req.names = ['use_sim_time']; future = parameters.call_async(req)
        spin(.3)
        checks['default_wall_clock_parameter'] = future.done() and not future.result().values[0].bool_value
        result.update(success=all(checks.values()), checks=checks, clock_publisher=False,
                      statuses=sorted(set(s['state'] for s in statuses)), command_count=len(commands))
    except Exception as exc: result['error'] = str(exc)
    finally:
        if child and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try: child.wait(timeout=5)
            except subprocess.TimeoutExpired: os.killpg(child.pid, signal.SIGKILL); child.wait()
            result['launch_exit_code'] = child.returncode
        log.close(); node.destroy_node(); rclpy.shutdown()
        (output/'result.json').write_text(json.dumps(result, indent=2)+'\n'); print(json.dumps(result, indent=2))
    if not result['success']: raise SystemExit(1)


if __name__ == '__main__': main()
