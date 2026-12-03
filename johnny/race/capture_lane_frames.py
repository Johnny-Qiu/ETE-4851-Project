#!/usr/bin/env python3
"""J21: save front + rear camera frames on the race course at several exposure/gain settings (never drives).

Cameras must be running (start_all.sh, any mode). ROS sourced. Car centred in the lane, on the course:
    python3 ~/ETE-4851-Project/johnny/race/capture_lane_frames.py --tag start_centre
Repeat at: start (centred), start (0.3 m left), mid-ramp, ~3 m before the turnaround tape, at the bottom looking
back down with the rear camera. Frames go to ~/ETE-4851-Project/johnny/race/frames/<date>/<tag>_<cam>_e<exp>_g<gain>.png
(upright 640x360, the exact image lane_node sees). Then: git add johnny/race/frames && git commit && git push.
Restores exposure 250 / gain 80 at the end.
"""
import argparse
import glob
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

SETTINGS = [(100, 30), (250, 80), (330, 80), (330, 150), (330, 255)]
DEVICES = {'front': '*Apr_21_2023*index0', 'rear': '*Sep_8_2023*index0'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', required=True, help='where the car is, e.g. start_centre, mid_ramp, before_tape')
    a = ap.parse_args()
    out = Path.home() / 'ETE-4851-Project/johnny/race/frames' / time.strftime('%Y%m%d')
    out.mkdir(parents=True, exist_ok=True)
    dev = {c: glob.glob('/dev/v4l/by-id/' + p)[0] for c, p in DEVICES.items()}
    rclpy.init()
    n = rclpy.create_node('capture_lane_frames')
    latest = {}

    def cb(cam):
        def f(m):
            latest[cam] = (time.monotonic(), np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1).copy())
        return f
    for cam in dev:
        n.create_subscription(Image, f'camera_wide/{cam}/image_raw', cb(cam), qos_profile_sensor_data)
    try:
        for exp, gain in SETTINGS:
            for d in dev.values():
                subprocess.run(['v4l2-ctl', '-d', d, '-c', f'exposure_time_absolute={exp}', '-c', f'gain={gain}'],
                               check=False)
            t_set = time.monotonic()
            while time.monotonic() - t_set < 1.5:      # let the new exposure reach the stream
                rclpy.spin_once(n, timeout_sec=0.05)
            for cam, (t, img) in latest.items():
                if t < t_set + 1.0:
                    print(f'{cam}: no fresh frame - are the cameras running?')
                    continue
                path = out / f'{a.tag}_{cam}_e{exp}_g{gain}.png'
                cv2.imwrite(str(path), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
                g = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)[150:]
                print(f'{path.name}: ground mean {g.mean():.0f}, p10 {np.percentile(g, 10):.0f}, '
                      f'p90 {np.percentile(g, 90):.0f}')
    finally:
        for d in dev.values():
            subprocess.run(['v4l2-ctl', '-d', d, '-c', 'exposure_time_absolute=250', '-c', 'gain=80'], check=False)
        n.destroy_node()
        rclpy.try_shutdown()
    print(f'saved in {out}')


if __name__ == '__main__':
    main()
