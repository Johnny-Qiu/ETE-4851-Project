"""Replay J21 images through staged LaneNode and measure actual DDS delivery.

Set an isolated ROS_DOMAIN_ID (for example 117) before running on the Pi.
Only /j21_replay image topics and /j21_probe/lane are used; no actuator topics.
This measures replay transport/processing, not live physical camera acceptance.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frames', type=Path)
    parser.add_argument('--config-dir', type=Path, required=True)
    parser.add_argument('--duration-s', type=float, default=20.)
    parser.add_argument('--warmup-s', type=float, default=3.)
    parser.add_argument('--fps', type=float, default=30.)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--separate-cameras', action='store_true', help='Experimental one-process-per-camera comparison')
    args = parser.parse_args()
    if not all(np.isfinite(v) for v in (args.duration_s, args.warmup_s, args.fps)) or args.duration_s < 1 or args.warmup_s < 0 or args.fps <= 0:
        parser.error('finite duration >=1 s, warmup >=0 s and fps >0 required')
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        parser.error('Set an isolated nonzero ROS_DOMAIN_ID for this replay')
    frames = {cam: [cv2.imread(str(p)) for p in sorted(args.frames.glob(f'*_{cam}_e*_g*.png'))]
              for cam in ('front', 'rear')}
    if any(not images or any(img is None or img.shape != (360, 640, 3) for img in images)
           for images in frames.values()):
        parser.error('Both cameras require upright 640x360 BGR J21 images')
    rclpy.init()
    node = rclpy.create_node('j21_replay_observer')
    counts = Counter()
    ages = defaultdict(list)
    indices = Counter()
    begin = time.monotonic() + args.warmup_s
    end = begin + args.duration_s
    pubs = {cam: node.create_publisher(Image, f'/j21_replay/{cam}/image_raw',
                                      QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            for cam in frames}

    def publish():
        for cam, images in frames.items():
            image = images[indices[cam] % len(images)]
            indices[cam] += 1
            msg = Image()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.height, msg.width, msg.encoding, msg.step = 360, 640, 'bgr8', 1920
            msg.data = image.tobytes()
            pubs[cam].publish(msg)
            if begin <= time.monotonic() < end:
                counts['published_' + cam] += 1

    def receive(msg):
        if begin <= time.monotonic() < end:
            data = json.loads(msg.data)
            cam = data['camera']
            counts['received_' + cam] += 1
            counts['usable_' + cam] += int(data['confidence'] >= .5)
            counts['tape_' + cam] += int(data['tape_distance_m'] is not None)
            ages[cam].append(1000 * (node.get_clock().now().nanoseconds / 1e9 - data['stamp']))

    node.create_subscription(String, '/j21_probe/lane', receive, 10)
    node.create_timer(1 / args.fps, publish)
    command = [sys.executable, '-m', 'robot_perception.lane_node', '--ros-args',
               '-r', 'race/lane:=/j21_probe/lane',
               '-p', 'tile_seams:=true', '-p', f'config_dir:={args.config_dir}']
    for cam in frames:
        command += ['-r', f'camera_wide/{cam}/image_raw:=/j21_replay/{cam}/image_raw']
    processes = []
    try:
        camera_sets = [(cam,) for cam in frames] if args.separate_cameras else [tuple(frames)]
        for cameras in camera_sets:
            camera_command = command + ['-r', f'__node:=j21_replay_{"_".join(cameras)}',
                                        '-p', f'cameras:=[{",".join(cameras)}]']
            processes.append(subprocess.Popen(camera_command, stdout=sys.stderr, stderr=sys.stderr,
                                               start_new_session=True))
        while time.monotonic() < end:
            if any(process.poll() is not None for process in processes):
                raise RuntimeError('A camera detector exited')
            rclpy.spin_once(node, timeout_sec=.01)
        from robot_perception import lane, lane_node
        report = dict(duration_s=args.duration_s, input_fps=args.fps, counts=dict(counts),
                      rates_hz={key: n / args.duration_s for key, n in counts.items()
                                if key.startswith(('published_', 'received_'))},
                      age_ms={cam: dict(mean=float(np.mean(values)), p95=float(np.percentile(values, 95)))
                              for cam, values in ages.items()},
                      source_sha256={Path(mod.__file__).name: hashlib.sha256(Path(mod.__file__).read_bytes()).hexdigest()
                                     for mod in (lane, lane_node)},
                      ros_domain_id=os.environ['ROS_DOMAIN_ID'],
                      architecture='Two single-camera processes' if args.separate_cameras else 'One two-camera process, matching lane.launch.py',
                      scope='Recorded J21 images through actual LaneNode and DDS; no physical camera/tape or actuator validation.')
        report['rate_passed'] = all(report['rates_hz'].get('received_' + cam, 0) >= 25 for cam in frames)
        args.output.write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2))
    finally:
        for process in processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()
    if not report['rate_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
