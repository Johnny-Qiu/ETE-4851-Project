#!/usr/bin/env python3
"""Save front + rear camera frames while you drive with the dashboard (never drives, never changes the camera).

For detector training: backgrounds at the event (grass, boundary, posts, people) and, if one is ever in view,
real opponents seen from our bumper height. Cameras must be running (start_all.sh, any mode). ROS sourced.

    python3 ~/ETE-4851-Project/johnny/perception/record_frames.py --tag grass
    (drive around with the dashboard as normal; Ctrl+C to stop)

Frames: ~/ETE-4851-Project/johnny/test_logs/<date>_<tag>/<cam>_<hhmmss_ms>.jpg, upright 640x360 (the image the
detector will see). One frame per camera every --interval s, skipped when the picture has not changed (car
parked), so 2 min of driving is ~200 frames, ~10-15 MB. Then commit + push that folder.
"""
import argparse
import datetime
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

CAMS = ('front', 'rear')


def to_bgr(m):
    img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding.lower().startswith('rgb') else img.copy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', default='grass', help='folder name, e.g. grass, grass_posts')
    ap.add_argument('--interval', type=float, default=1.0, help='seconds between saved frames per camera')
    ap.add_argument('--min-change', type=float, default=2.0, help='mean grey change needed to save again')
    a = ap.parse_args()
    out = Path.home() / 'ETE-4851-Project/johnny/test_logs' / f'{datetime.date.today():%Y-%m-%d}_{a.tag}'
    out.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = rclpy.create_node('record_frames')
    last = {c: (0., None) for c in CAMS}
    count = {c: 0 for c in CAMS}

    def cb(cam):
        def f(m):
            now = time.monotonic()
            t, prev = last[cam]
            if now - t < a.interval:
                return
            img = to_bgr(m)
            small = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (96, 54)).astype(np.float32)
            if prev is not None and float(np.mean(np.abs(small - prev))) < a.min_change:
                last[cam] = (now, prev)
                return
            name = f'{cam}_{datetime.datetime.now():%H%M%S_%f}'[:-3] + '.jpg'
            cv2.imwrite(str(out / name), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
            last[cam] = (now, small)
            count[cam] += 1
        return f

    for cam in CAMS:
        node.create_subscription(Image, f'camera_wide/{cam}/image_raw', cb(cam), qos_profile_sensor_data)
    print(f'recording to {out} (Ctrl+C to stop)')
    t0 = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=1.)
            if int(time.monotonic() - t0) % 10 == 0:
                print(f'\r{int(time.monotonic() - t0)} s  front {count["front"]}  rear {count["rear"]}', end='', flush=True)
    except KeyboardInterrupt:
        pass
    print(f'\nsaved front {count["front"]}, rear {count["rear"]} -> {out}')
    if not any(count.values()):
        print('no frames: are the cameras running (start_all.sh)? is ROS sourced?')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
