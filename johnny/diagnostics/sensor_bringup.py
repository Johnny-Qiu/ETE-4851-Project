#!/usr/bin/env python3
"""Sensor bring-up check for the replacement LiDAR + cameras (Wed 2026-12-09, J34). READ-ONLY: it only subscribes and
reads files; it never publishes a command, never arms, never touches the drive.

Run on the Pi with the normal stack up (`bash ~/ETE-4851-Project/johnny/start_all.sh`, car disarmed, wheels up or on
the ground, it does not matter). One PASS/FAIL line per check and a SUMMARY line.

    python3 ~/ETE-4851-Project/johnny/diagnostics/sensor_bringup.py --devices-only        # before start_all.sh
    python3 ~/ETE-4851-Project/johnny/diagnostics/sensor_bringup.py --front-m 0.50        # box straight ahead
    python3 ~/ETE-4851-Project/johnny/diagnostics/sensor_bringup.py --left                # box on the car's LEFT

Checks
  devices   the LiDAR serial port and the two camera paths the start scripts open (by-id names carry each unit's
            serial number: a replacement unit of the same model has a DIFFERENT name) exist; else the present
            candidates and the line to change
  lidar     /scan >= 9 Hz, frame_id = lidar_mount.json frame, > 80 % valid ranges
  front     (--front-m D) nearest return within +-10 deg of the car's front is D +- 0.05 m from the LiDAR centre
            (tape from the LiDAR's spin axis to the box face)
  left      (--left) the nearest return within 1.0 m lies at +90 +- 25 deg (car frame, left = +): catches a
            mirrored / rotated mount (lidar_mount.json upside_down, yaw)
  tf        base_link -> laser transform present and equal to lidar_mount.json (start_lidar_tf.sh)
  cameras   /camera_wide/{front,rear}/image_raw >= 15 Hz, mean brightness 20-235 (not black / not white); one frame
            each saved to ~/test_logs/bringup_<time>/ for the C9 calibration check
  base      /drive/status alive (base_node), firmware, imu_jumps
"""
import argparse
import glob
import json
import math
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
JOHNNY = HERE.parent
REPO = JOHNNY.parent
sys.path.insert(0, str(JOHNNY))
import lidar_mount  # noqa: E402

LIDAR_SCRIPT = REPO / 'Updated Files' / 'start_lidar.sh'
CAMERA_SCRIPT = JOHNNY / 'cameras' / 'start_cameras_wide.sh'
CAMERAS = ('front', 'rear')
MIN_SCAN_HZ, MIN_VALID, FRONT_TOL_M, MIN_CAM_HZ = 9., .80, .05, 15.


# ------------------------------------------------------------------------------------------------ pure checks
def line(ok, name, msg):
    return f"{'PASS' if ok else 'FAIL'} {name}: {msg}"


def configured_paths(lidar_text, camera_text):
    """Device paths the start scripts open: {'lidar': ..., 'front': ..., 'rear': ...} (None if not found)."""
    m = re.search(r'serial_port:=(\S+)', lidar_text)
    out = {'lidar': m.group(1) if m else None}
    for cam in CAMERAS:
        m = re.search(r'^%s=(\S+)' % cam.upper(), camera_text, re.M)
        out[cam] = m.group(1) if m else None
    return out


def device_check(name, configured, present, kind):
    """configured path vs the /dev/.../by-id entries present. kind: 'lidar' (CP210x serial) or 'camera' (video-index0)."""
    if configured and configured in present:
        return True, line(True, f'device {name}', configured)
    want = (lambda p: 'CP210' in p or 'UART' in p) if kind == 'lidar' else (lambda p: p.endswith('video-index0'))
    cands = sorted(p for p in present if want(p))
    script = LIDAR_SCRIPT.name if kind == 'lidar' else CAMERA_SCRIPT.name
    hint = (f'; present: {", ".join(cands)}. Put the right one in {script}'
            + (' (front/rear: unplug one camera and run --devices-only again to tell them apart)' if kind == 'camera' else '')
            if cands else '; no candidate device found (plugged in? USB cable?)')
    return False, line(False, f'device {name}', f'{configured} is missing' + hint)


def rate_hz(stamps):
    return (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) >= 2 and stamps[-1] > stamps[0] else 0.


def valid_share(ranges, rmin, rmax):
    rs = list(ranges)
    return sum(1 for r in rs if math.isfinite(r) and rmin <= r <= rmax) / len(rs) if rs else 0.


def scan_points(ranges, angle_min, angle_inc, rmin, rmax, mount):
    """Valid returns as (range from the LiDAR, bearing in the car frame deg, x, y) with the mount maths of the TF."""
    out = []
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and max(rmin, .05) <= r <= rmax):
            continue
        x, y = lidar_mount.to_base(mount, r, angle_min + i * angle_inc)
        out.append((r, math.degrees(math.atan2(y - mount['y'], x - mount['x'])), x, y))
    return out


def nearest(points, centre_deg=None, half_deg=180., max_m=math.inf):
    sel = [p for p in points if p[0] <= max_m and (centre_deg is None or abs((p[1] - centre_deg + 180) % 360 - 180) <= half_deg)]
    return min(sel, default=None)


def front_check(points, front_m):
    p = nearest(points, 0., 10., front_m + .5)
    if p is None:
        return False, line(False, 'front', f'no return within +-10 deg of straight ahead closer than {front_m + .5:.2f} m')
    ok = abs(p[0] - front_m) <= FRONT_TOL_M
    return ok, line(ok, 'front', f'nearest ahead {p[0]:.3f} m at {p[1]:+.1f} deg, tape {front_m:.3f} m '
                                 f'(diff {p[0] - front_m:+.3f}, tol {FRONT_TOL_M})')


def left_check(points, max_m=1.):
    p = nearest(points, max_m=max_m)
    if p is None:
        return False, line(False, 'left', f'no return within {max_m} m (box on the LEFT side, ~0.5 m away?)')
    ok = abs(p[1] - 90.) <= 25.
    hint = '' if ok else (' -> mirrored: check upside_down in lidar_mount.json' if abs(p[1] + 90.) <= 25.
                          else ' -> rotated: measure yaw with lidar_front_check.py')
    return ok, line(ok, 'left', f'nearest object {p[0]:.2f} m at {p[1]:+.1f} deg (want +90){hint}')


def brightness(data, step, height, stride=97):
    """Mean byte value of an 8-bit image (bgr8/rgb8/mono8), sampling every `stride`-th byte."""
    n = min(len(data), step * height)
    if n == 0:
        return 0.
    sample = data[0:n:stride]
    return sum(sample) / len(sample)


def camera_check(name, stamps, mean):
    hz = rate_hz(stamps)
    if not stamps:
        return False, line(False, f'camera {name}', 'no image on /camera_wide/%s/image_raw' % name)
    ok = hz >= MIN_CAM_HZ and 20 <= mean <= 235
    return ok, line(ok, f'camera {name}', f'{hz:.1f} Hz (>= {MIN_CAM_HZ:g}), mean brightness {mean:.0f} (20-235)')


def lidar_check(stamps, frame, valid, want_frame):
    hz = rate_hz(stamps)
    if not stamps:
        return False, line(False, 'lidar', 'no /scan message')
    ok = hz >= MIN_SCAN_HZ and frame == want_frame and valid > MIN_VALID
    return ok, line(ok, 'lidar', f'{hz:.1f} Hz (>= {MIN_SCAN_HZ:g}), frame {frame!r} (want {want_frame!r}), '
                                 f'valid {100 * valid:.0f} % (> {100 * MIN_VALID:.0f})')


def tf_check(t, mount, tol=.01):
    """t = (x, y, z, roll, pitch, yaw) of base_link -> laser, or None."""
    if t is None:
        return False, line(False, 'tf', f"base_link -> {mount['frame']} missing (start_lidar_tf.sh running?)")
    want = (mount['x'], mount['y'], mount['z'], mount['roll'], 0., mount['yaw'])
    err = max(abs(math.remainder(a - b, 2 * math.pi)) if i >= 3 else abs(a - b) for i, (a, b) in enumerate(zip(t, want)))
    ok = err <= tol
    return ok, line(ok, 'tf', 'base_link -> %s xyz (%.3f, %.3f, %.3f) rpy (%.2f, %.2f, %.2f), max diff %.3f vs lidar_mount.json'
                    % (mount['frame'], *t, err))


def base_check(status, age_s):
    if status is None:
        return False, line(False, 'base', 'no /drive/status (base_node / car.launch.py running?)')
    ok = age_s < 2.
    return ok, line(ok, 'base', f"base_node alive ({age_s:.1f} s ago), state {status.get('state')}, fw {status.get('fw')}, "
                                f"imu_jumps {status.get('imu_jumps')}")


def rpy(q):
    x, y, z, w = q
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(max(-1., min(1., 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


# ------------------------------------------------------------------------------------------------ on the car
def device_lines():
    present = glob.glob('/dev/serial/by-id/*') + glob.glob('/dev/v4l/by-id/*')
    paths = configured_paths(LIDAR_SCRIPT.read_text(), CAMERA_SCRIPT.read_text())
    return [device_check('lidar', paths['lidar'], present, 'lidar')] + \
           [device_check(f'camera {c}', paths[c], present, 'camera') for c in CAMERAS]


def ros_lines(a, mount):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('sensor_bringup')
    got = {'scan': [], 'scan_msg': None, 'status': None, 'status_t': None}
    cams = {c: {'t': [], 'msg': None} for c in CAMERAS}

    def on_scan(m):
        got['scan'].append(time.monotonic()); got['scan_msg'] = m

    def on_status(m):
        try:
            got['status'] = json.loads(m.data)
        except ValueError:
            got['status'] = {'state': 'unparsable'}
        got['status_t'] = time.monotonic()

    def on_image(c):
        def cb(m):
            cams[c]['t'].append(time.monotonic()); cams[c]['msg'] = m
        return cb
    node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    node.create_subscription(String, '/drive/status', on_status, 10)
    for c in CAMERAS:
        node.create_subscription(Image, f'/camera_wide/{c}/image_raw', on_image(c), qos_profile_sensor_data)
    tf_buf = None
    try:
        from tf2_ros import Buffer, TransformListener
        tf_buf = Buffer(); TransformListener(tf_buf, node)
    except ImportError:
        pass
    end = time.monotonic() + a.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    out = []
    m = got['scan_msg']
    out.append(lidar_check(got['scan'], m.header.frame_id if m else None,
                           valid_share(m.ranges, m.range_min, m.range_max) if m else 0., mount['frame']))
    if m is not None:
        pts = scan_points(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max, mount)
        if a.front_m is not None:
            out.append(front_check(pts, a.front_m))
        if a.left:
            out.append(left_check(pts))
    t = None
    if tf_buf is not None:
        try:
            from rclpy.time import Time
            tr = tf_buf.lookup_transform('base_link', mount['frame'], Time()).transform
            t = (tr.translation.x, tr.translation.y, tr.translation.z,
                 *rpy((tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w)))
        except Exception:   # noqa: BLE001 (any tf2 lookup error = missing)
            t = None
    out.append(tf_check(t, mount))
    folder = Path.home() / 'test_logs' / time.strftime('bringup_%Y%m%d_%H%M%S')
    for c in CAMERAS:
        msg = cams[c]['msg']
        mean = brightness(msg.data, msg.step, msg.height) if msg else 0.
        out.append(camera_check(c, cams[c]['t'], mean))
        if msg is not None:
            folder.mkdir(parents=True, exist_ok=True)
            out.append((None, f'INFO camera {c}: frame {msg.width}x{msg.height} {msg.encoding} -> {save_frame(msg, folder / c)}'))
    out.append(base_check(got['status'], time.monotonic() - got['status_t'] if got['status_t'] else math.inf))
    node.destroy_node()
    rclpy.shutdown()
    return out


def save_frame(msg, stem):
    """PNG through cv2 when present (it is on the Pi: mjpeg_camera.py), else a binary PPM/PGM."""
    try:
        import cv2
        import numpy as np
        ch = 1 if msg.encoding == 'mono8' else 3
        img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
        img = img.reshape(msg.height, msg.width, ch)
        if msg.encoding == 'rgb8':
            img = img[:, :, ::-1]
        path = f'{stem}.png'
        cv2.imwrite(path, img)
        return path
    except ImportError:
        path = f"{stem}.{'pgm' if msg.encoding == 'mono8' else 'ppm'}"
        with open(path, 'wb') as f:
            f.write(b'P5' if msg.encoding == 'mono8' else b'P6')
            f.write(f'\n{msg.width} {msg.height}\n255\n'.encode())
            f.write(bytes(msg.data))
        return path


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--front-m', type=float, help='tape distance, LiDAR spin axis -> box face straight ahead (m)')
    p.add_argument('--left', action='store_true', help='a box is on the car\'s LEFT (~0.5 m): check the mount mirror')
    p.add_argument('--seconds', type=float, default=5., help='listen this long')
    p.add_argument('--devices-only', action='store_true', help='only the /dev checks (no ROS needed)')
    a = p.parse_args(argv)
    mount = lidar_mount.load()
    results = device_lines()
    if not a.devices_only:
        results += ros_lines(a, mount)
    for _, text in results:
        print(text)
    checks = [(ok, t) for ok, t in results if ok is not None]   # INFO lines are not checks
    fails = [t.split(':')[0][5:] for ok, t in checks if not ok]
    print(f"SUMMARY: {'PASS' if not fails else 'FAIL'} ({len(checks) - len(fails)}/{len(checks)} ok"
          + (f'; failed: {", ".join(fails)}' if fails else '') + ')')
    return 0 if not fails else 1


if __name__ == '__main__':
    sys.exit(main())
