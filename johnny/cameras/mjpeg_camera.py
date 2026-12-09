#!/usr/bin/env python3
"""Wide-FOV camera node for the NexiGo N60 (johnny/dev).

Grabs MJPEG from the camera (30 fps at every size, ~3-10 MB/s of USB) and decodes it on the Pi with
libjpeg's built-in downscaling (decode_scale 2 = half size, much cheaper than full decode + resize).

Publishes (per camera namespace, e.g. /camera_wide/front):
  image_raw             sensor_msgs/Image, bgr8, decoded (and optionally downscaled) frame
  image_raw/compressed  sensor_msgs/CompressedImage, the camera's own JPEG, untouched (free; for previews/logging)
                        NOTE: not rotated - it is the camera's raw orientation even when rotate=180

Parameters: video_device, width, height, fps, decode_scale (1|2|4|8), frame_id, publish_compressed, buffers,
rotate (0|180; both N60s are mounted upside down, so the start script uses 180).
Low latency comes from reading continuously in our own thread, not from a tiny buffer: with buffers=1 the
driver has nowhere to put the next frame while we decode, so every other frame was dropped (15 of 30 fps).
Exposure/gain/brightness are set by the start script with v4l2-ctl, same as start_cameras_fast.sh.

Every frame is checked for a complete JPEG (ends in FF D9) and a successful decode; bad frames are dropped
and counted (usb_cam's mjpeg2rgb gave half-green frames here, so this is logged rather than assumed away).
"""
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

DECODE_FLAGS = {1: cv2.IMREAD_COLOR, 2: cv2.IMREAD_REDUCED_COLOR_2,
                4: cv2.IMREAD_REDUCED_COLOR_4, 8: cv2.IMREAD_REDUCED_COLOR_8}
STATS_PERIOD_S = 5.0


class MjpegCamera(Node):
    def __init__(self):
        super().__init__('mjpeg_camera')
        p = self.declare_parameter
        self.device = p('video_device', '/dev/video0').value
        self.width = int(p('width', 1024).value)
        self.height = int(p('height', 576).value)
        self.fps = float(p('fps', 30.0).value)
        self.scale = int(p('decode_scale', 2).value)
        self.frame_id = p('frame_id', 'camera').value
        self.publish_compressed = bool(p('publish_compressed', True).value)
        self.buffers = int(p('buffers', 4).value)
        self.rotate = int(p('rotate', 0).value)
        if self.rotate not in (0, 180):
            raise ValueError(f'rotate must be 0 or 180, got {self.rotate}')
        if self.scale not in DECODE_FLAGS:
            raise ValueError(f'decode_scale must be one of {sorted(DECODE_FLAGS)}, got {self.scale}')

        self.pub = self.create_publisher(Image, 'image_raw', qos_profile_sensor_data)
        self.pub_jpeg = (self.create_publisher(CompressedImage, 'image_raw/compressed', qos_profile_sensor_data)
                         if self.publish_compressed else None)

        self.cap = self._open()
        self.running = True
        self.stats = dict(frames=0, bad=0, decode_s=0.0, kbytes=0.0)
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _open(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            raise RuntimeError(f'cannot open {self.device} - is another camera script still running? '
                               f'(check: fuser -v $(readlink -f {self.device}))')
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, self.buffers)   # >=2, or the driver drops every other frame
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)       # give us the raw JPEG bytes; we decode (downscaled) ourselves
        fourcc = int(cap.get(cv2.CAP_PROP_FOURCC)).to_bytes(4, 'little').decode(errors='replace')
        w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info(f'{self.device}: {fourcc} {w}x{h} @{cap.get(cv2.CAP_PROP_FPS):.0f}, '
                               f'decode 1/{self.scale} -> {w // self.scale}x{h // self.scale} bgr8, rotate {self.rotate}')
        if fourcc != 'MJPG' or (w, h) != (self.width, self.height):
            self.get_logger().warning(f'camera did not accept MJPG {self.width}x{self.height}')
        return cap

    def _loop(self):
        last_stats = time.monotonic()
        while self.running and rclpy.ok():
            ok, buf = self.cap.read()
            stamp = self.get_clock().now().to_msg()
            if not ok or buf is None:
                self.stats['bad'] += 1
                time.sleep(0.01)
                continue
            data = buf.reshape(-1)
            if data.size < 4 or data[-2] != 0xFF or data[-1] != 0xD9:   # truncated JPEG (end marker missing)
                data = np.trim_zeros(data, 'b')                          # some drivers pad the buffer with zeros
                if data.size < 4 or data[-2] != 0xFF or data[-1] != 0xD9:
                    self.stats['bad'] += 1
                    continue
            t0 = time.perf_counter()
            img = cv2.imdecode(data, DECODE_FLAGS[self.scale])
            self.stats['decode_s'] += time.perf_counter() - t0
            if img is None:
                self.stats['bad'] += 1
                continue
            if self.rotate == 180:
                img = cv2.rotate(img, cv2.ROTATE_180)
            self.stats['frames'] += 1
            self.stats['kbytes'] += data.size / 1024

            msg = Image()
            msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
            msg.height, msg.width = img.shape[:2]
            msg.encoding, msg.is_bigendian, msg.step = 'bgr8', 0, img.shape[1] * 3
            msg.data = img.tobytes()
            self.pub.publish(msg)
            if self.pub_jpeg is not None:
                jm = CompressedImage()
                jm.header = msg.header
                jm.format = 'jpeg'
                jm.data = data.tobytes()
                self.pub_jpeg.publish(jm)

            now = time.monotonic()
            if now - last_stats >= STATS_PERIOD_S:
                s, dt = self.stats, now - last_stats
                n = max(s['frames'], 1)
                self.get_logger().info(f"{s['frames'] / dt:.1f} fps, decode {1000 * s['decode_s'] / n:.1f} ms/frame, "
                                       f"JPEG {s['kbytes'] / n:.0f} KB/frame, bad frames {s['bad']}")
                self.stats = dict(frames=0, bad=0, decode_s=0.0, kbytes=0.0)
                last_stats = now

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=2)
        self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = MjpegCamera()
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
