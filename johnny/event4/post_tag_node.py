#!/usr/bin/env python3
"""Event 4 post tags from the front camera -> /perception/post_tags_camera (std_msgs/String JSON). 2026-12-11.

The game adapter (game_car.launch.py camera_post_seed:=true) uses these only to retry a LiDAR post fit that failed
(robot_perception/post_fit.py PostLocalizer._camera_fit); docking itself stays on the LiDAR fit.

Detects ArUco 4x4_50 tags, inverted ones too (the 12-11 practice post tag = white-border 4x4 id 10, white square 4.5 in = 0.1143 m), on the full
1280x720 front JPEG. Camera model from johnny/config/camera_geometry.json "front" (J33 calibration: focal at 640 px,
lens_x 0.17 m, height 0.237 m, tilt 6.3 deg down). Message:
  {"stamp": <image stamp s>, "tags": [{"id", "x", "y", "dist", "bearing_deg", "px"}]}   x, y = tag centre, base_link
Run (e4_start.sh does this): python3 post_tag_node.py [--size 0.1143] [--families aruco4x4,36h11]
"""
import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

FAMS = {'aruco4x4': cv2.aruco.DICT_4X4_50, '16h5': cv2.aruco.DICT_APRILTAG_16h5,
        '25h9': cv2.aruco.DICT_APRILTAG_25h9, '36h11': cv2.aruco.DICT_APRILTAG_36h11}
GEOM = Path(__file__).resolve().parents[1] / 'config' / 'camera_geometry.json'


class PostTagNode(Node):
    def __init__(self, a):
        super().__init__('post_tag_camera')
        self.a = a
        g = json.loads(GEOM.read_text())
        f = g['front']
        self.f640 = (float(f['focal_x_px']), float(f['focal_y_px']))
        self.lens_x = float(f.get('lens_x_m', .17))
        self.tilt = math.radians(float(f.get('tilt_deg', 0.)))
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.detectInvertedMarker = True
        self.dets = [(n, cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(FAMS[n]), params))
                     for n in a.families.split(',')]
        s = a.size / 2
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
        self.K = None
        self.pub = self.create_publisher(String, '/perception/post_tags_camera', 10)
        self.create_subscription(CompressedImage, a.topic, self.cb, qos_profile_sensor_data)
        self.n = self.hits = 0
        self.t_log = time.time()
        self.busy_s = 0.
        self.t_last = 0.
        self.get_logger().info(f'max {a.max_hz} Hz, {"half" if a.half else "full"} size; post tags: {a.topic}, families {a.families}, tag {a.size} m, '
                               f'focal@640 {self.f640[0]:.0f} px, lens_x {self.lens_x} m, tilt {math.degrees(self.tilt):.1f} deg')

    def cb(self, msg):
        t0 = time.time()
        if t0 - self.t_last < 1. / self.a.max_hz:      # CPU cap (12-11 08:15: full-rate full-size = 117 % CPU, load 15)
            return
        self.t_last = t0
        flag = cv2.IMREAD_REDUCED_GRAYSCALE_2 if self.a.half else cv2.IMREAD_GRAYSCALE
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), flag)
        if img is None:
            return
        h, w = img.shape[:2]
        if self.K is None:
            k = w / 640.
            self.K = np.array([[self.f640[0] * k, 0, w / 2], [0, self.f640[1] * k, h / 2], [0, 0, 1]], float)
        tags = []
        for name, det in self.dets:
            corners, ids, _ = det.detectMarkers(img)
            if ids is None:
                continue
            for c, i in zip(corners, ids.flatten()):
                c = c.reshape(4, 2).astype(np.float32)
                ok, rvec, tvec = cv2.solvePnP(self.obj, c, self.K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok:
                    continue
                cx, cy, cz = (float(v) for v in tvec.flatten())    # camera: x right, y down, z forward
                fwd = cz * math.cos(self.tilt) - cy * math.sin(self.tilt)   # level the 6.3 deg tilt
                left = -cx
                x, y = self.lens_x + fwd, left
                side = float(np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)]))
                tags.append(dict(id=int(i), family=name, x=round(x, 3), y=round(y, 3), dist=round(math.hypot(fwd, left), 3),
                                 bearing_deg=round(math.degrees(math.atan2(left, fwd)), 1), px=round(side)))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not rclpy.ok():
            return
        try:
            self.pub.publish(String(data=json.dumps(dict(stamp=stamp, tags=tags))))
        except Exception:   # shutting down (Ctrl+C / SIGINT from e4_go.sh)
            return
        self.n += 1
        self.hits += bool(tags)
        self.busy_s += time.time() - t0
        if time.time() - self.t_log >= 5.:
            dt = time.time() - self.t_log
            last = (f"id {tags[0]['id']} at {tags[0]['dist']:.2f} m, {tags[0]['bearing_deg']:+.1f} deg" if tags else 'none')
            self.get_logger().info(f'{self.n / dt:.1f} fps, {self.hits} with a tag, {1000 * self.busy_s / max(self.n, 1):.0f} ms/frame, last: {last}')
            self.n = self.hits = 0
            self.busy_s = 0.
            self.t_log = time.time()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--size', type=float, default=.1143, help='tag square edge, m: the WHITE square of the inverted practice tag = 4.5 in')
    ap.add_argument('--families', default='aruco4x4')
    ap.add_argument('--max-hz', type=float, default=5.)
    ap.add_argument('--full', dest='half', action='store_false', help='decode full 1280x720 (default half: 640x360)')
    ap.add_argument('--topic', default='/camera_wide/front/image_raw/compressed')
    a, _ = ap.parse_known_args()
    rclpy.init()
    node = PostTagNode(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
