"""Capture stationary calibration evidence from the two upright ROS cameras.

Source ROS and put robot_perception on PYTHONPATH. This tool only subscribes
to images. With --sweep it temporarily changes V4L2 settings and restores
the recorded values. Set --offset-m positive for a car left of the lane.
Tape distances are measured from each lens to the first edge in its view.
"""
import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import time

import cv2
import numpy as np

from robot_perception.lane import CameraModel, LaneDetector

CAMERAS = {'front': '*Apr_21_2023*index0', 'rear': '*Sep_8_2023*index0'}
CONTROLS = ('auto_exposure', 'exposure_time_absolute', 'gain', 'brightness')
# A/B/A at constant gain and brightness checks whether exposure is effective.
# Then increase gain at fixed exposure. Both N60s report a gain range of 0–100.
SWEEP = ((100, 30), (250, 30), (100, 30), (250, 80), (330, 80))


def v4l(device, *args):
    return subprocess.run(['v4l2-ctl', '-d', str(device), *args],
                          check=True, capture_output=True, text=True, timeout=4).stdout


def read_controls(device):
    output = v4l(device, '-C', ','.join(CONTROLS))
    values = {name: int(value) for name, value in re.findall(r'(\w+):\s*(-?\d+)', output)}
    if set(values) != set(CONTROLS):
        raise ValueError(f'Incomplete camera readback for {device}: {output}')
    return values


def set_controls(device, values):
    # Absolute exposure is writable only in manual mode. Restore auto last
    # when returning an auto-exposure camera to its original state.
    v4l(device, '-c', 'auto_exposure=1')
    v4l(device, '-c', ','.join(f'{k}={values[k]}' for k in CONTROLS[1:]))
    if values['auto_exposure'] != 1:
        v4l(device, '-c', f'auto_exposure={values["auto_exposure"]}')


def score(images, camera, offset, tape, no_tape, output):
    detector = LaneDetector(camera, tile_seams=True)
    samples = []
    for image in images:
        result = detector.detect(image)
        ground = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)[camera.v0:]
        samples.append(dict(result, ground_median_luma=float(np.median(ground)),
                            ground_clipped_fraction=float(np.mean(ground >= 252))))
    if images:
        cv2.imwrite(str(output.with_suffix('.png')), images[-1])
        cv2.imwrite(str(output.with_name(output.name + '_overlay.png')), detector.draw(images[-1]))
    usable = [row for row in samples if row['confidence'] >= .5]
    tapes = [row['tape_distance_m'] for row in usable if row['tape_distance_m'] is not None]
    def median(values):
        return float(np.median(values)) if values else None
    observed = median([row['lateral_offset_m'] for row in usable])
    tape_observed = median(tapes)
    return dict(
        samples=samples, usable_count=len(usable),
        median_ground_luma=median([row['ground_median_luma'] for row in samples]),
        expected_offset_m=offset, median_offset_m=observed,
        offset_passed=None if offset is None else bool(
            len(samples) >= 15 and sum(abs(row['lateral_offset_m'] - offset) <= .10
                                       for row in usable) >= .9 * len(samples)),
        expected_tape_m=tape, median_tape_m=tape_observed,
        tape_passed=None if tape is None and not no_tape else bool(
            len(samples) >= 15 and (not any(row['tape_distance_m'] is not None for row in samples)
                if no_tape else sum(abs(value - tape) <= .15 for value in tapes) >= .9 * len(samples))),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True, help='New output directory for JSON and images')
    parser.add_argument('--offset-m', type=float)
    parser.add_argument('--front-tape-m', type=float)
    parser.add_argument('--rear-tape-m', type=float)
    parser.add_argument('--no-tape', action='store_true')
    parser.add_argument('--sweep', action='store_true')
    args = parser.parse_args()
    tape = {'front': args.front_tape_m, 'rear': args.rear_tape_m}
    if args.offset_m is not None and (not math.isfinite(args.offset_m) or abs(args.offset_m) >= .762):
        parser.error('Offset must be finite and inside the 1.524 m lane')
    if any(value is not None and (not .3 <= value < 4 or args.no_tape) for value in tape.values()):
        parser.error('A tape reference must be 0.3–4 m and cannot be combined with --no-tape')

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    models = {cam: CameraModel.from_config(args.config_dir, cam) for cam in CAMERAS}
    links = Path('/dev/v4l/by-id')
    devices = {cam: next(links.glob(pattern)) for cam, pattern in CAMERAS.items()}
    initial = {cam: read_controls(device) for cam, device in devices.items()}
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(reference='Distance to first tape edge from each lens', initial=initial, runs=[])
    rclpy.init()
    node = rclpy.create_node('ramp_camera_calibration')
    latest = {}

    def callback(cam):
        def receive(msg):
            model = models[cam]
            if (msg.encoding != 'bgr8' or (msg.width, msg.height) != (model.w, model.h)
                    or msg.step < msg.width * 3 or len(msg.data) != msg.height * msg.step):
                return
            latest[cam] = (time.monotonic(), msg)
        return receive

    for cam in CAMERAS:
        node.create_subscription(Image, f'/camera_wide/{cam}/image_raw', callback(cam),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def collect(seconds, samples=None):
        end = time.monotonic() + seconds
        accepted = dict.fromkeys(CAMERAS, 0.)
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.04)
            if samples is None:
                continue
            for cam, (arrived, msg) in latest.items():
                if arrived - accepted[cam] < .19 or time.monotonic() - arrived > .10:
                    continue
                image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width*3]
                samples[cam].append(image.reshape(msg.height, msg.width, 3).copy())
                accepted[cam] = arrived

    try:
        collect(2.)
        if set(latest) != set(CAMERAS):
            raise RuntimeError(f'Both camera streams are required. Receiving {list(latest)}')
        for index, setting in enumerate(SWEEP if args.sweep else [None]):
            requested = None
            if setting is not None:
                exposure, gain = setting
                requested = dict(zip(CONTROLS, (1, exposure, gain, 128)))
                for device in devices.values():
                    set_controls(device, requested)
                collect(1.2)
            readback = {cam: read_controls(device) for cam, device in devices.items()}
            if requested is not None and any(values != requested for values in readback.values()):
                raise RuntimeError(f'Camera did not accept {requested}: {readback}')
            samples = {cam: [] for cam in CAMERAS}
            collect(4., samples)
            run = dict(requested=requested, readback=readback, cameras={})
            for cam, images in samples.items():
                direction = 1 if cam == 'front' else -1
                offset = None if args.offset_m is None else direction * args.offset_m
                run['cameras'][cam] = score(images, models[cam], offset, tape[cam],
                                            args.no_tape, args.output / f'{index:02d}_{cam}')
            report['runs'].append(run)
    finally:
        if args.sweep:
            report['restored'] = {}
            for cam, device in devices.items():
                try:
                    set_controls(device, initial[cam])
                    report['restored'][cam] = read_controls(device)
                except (subprocess.SubprocessError, ValueError) as exc:
                    report['restored'][cam] = {'error': str(exc)}
        node.destroy_node()
        rclpy.try_shutdown()
        (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
