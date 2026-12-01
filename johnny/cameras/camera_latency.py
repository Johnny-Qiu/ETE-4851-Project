#!/usr/bin/env python3
"""Camera pipeline probe: what a perception node would actually get.

    python3 camera_latency.py [--topic /camera_wide/front/image_raw] [--seconds 15]

Per frame: arrival rate, age on arrival (now - header stamp; the stamp is taken when mjpeg_camera.py read the
frame, so this is decode + rotate + ROS transport, not exposure or USB time), and the cost of a typical cheap
processing step at three resolutions (grey -> blur -> threshold dark pixels -> row-wise line centre), which is what
the rope / black-line detector will roughly do. Read-only; does not change camera settings.
"""
import argparse
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def line_step(img):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    g = cv2.GaussianBlur(g, (5, 5), 0)
    dark = (g < 60).astype(np.uint8)
    rows = dark[dark.shape[0] // 2:]
    cols = np.arange(rows.shape[1])
    w = rows.sum(axis=1)
    centres = (rows * cols).sum(axis=1) / np.maximum(w, 1)
    return float(np.median(centres[w > 3])) if (w > 3).any() else None


class Probe(Node):
    def __init__(self, topic):
        super().__init__('camera_latency_probe')
        self.ages, self.arrivals, self.proc = [], [], {}
        self.shape = None
        self.create_subscription(Image, topic, self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.ages.append(now - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9))
        self.arrivals.append(time.monotonic())
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        self.shape = img.shape
        for name, size in (('native', None), ('320x180', (320, 180)), ('160x90', (160, 90))):
            t = time.perf_counter()
            line_step(img if size is None else cv2.resize(img, size, interpolation=cv2.INTER_AREA))
            self.proc.setdefault(name, []).append(time.perf_counter() - t)


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(q * len(v)))] if v else float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/camera_wide/front/image_raw')
    ap.add_argument('--seconds', type=float, default=15)
    a = ap.parse_args()
    rclpy.init()
    n = Probe(a.topic)
    end = time.monotonic() + a.seconds
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    if len(n.arrivals) < 2:
        print(f'{a.topic}: no frames')
        return
    gaps = np.diff(n.arrivals)
    print(f'{a.topic}: {len(n.arrivals) / (n.arrivals[-1] - n.arrivals[0]):.1f} fps, frame {n.shape}, '
          f'gap p95 {1000 * pct(gaps, .95):.0f} ms, max {1000 * gaps.max():.0f} ms')
    print(f'  age on arrival: median {1000 * pct(n.ages, .5):.0f} ms, p95 {1000 * pct(n.ages, .95):.0f} ms')
    for k, v in n.proc.items():
        print(f'  line step at {k}: median {1000 * pct(v, .5):.1f} ms, p95 {1000 * pct(v, .95):.1f} ms')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
