"""Combined sensor dashboard + manual WASD driving (johnny/dev).

Based on "Updated Files/sensor_viewer/all_sensors.py". Motor control, arming,
watchdog and encoder stall stop are the unchanged Bridge from
"Updated Files/wasd_demo/dashboard.py"; this file only replaces the browser
page and adds the 'steer' action (Center steering) to the allowed commands.

Default is receive-only. --enable-drive starts the WASD controller DISARMED.
--demo uses the Bridge's simulated board and never opens the Nucleo port.
Event card (with --enable-drive): pick Teleop, Tug of war or Speed race and Start / GO / Stop from the page. The
dashboard hands the Nucleo port to the event program and takes it back afterwards (event_runner.py).
--tug-status FILE (older view-only mode) never opens the Nucleo port either: board fields come from the file the tug-of-war demo
writes (johnny/tug_of_war/high_school_demo.py, ~/tug_status.json), plus a Tug card with target heading and error.
"""
import argparse
import json
import math
import os
from pathlib import Path
import secrets
import signal
import re
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

PACKAGE = Path(__file__).resolve().parents[2] / 'Updated Files'
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'diagnostics'))
import ups_status  # noqa: E402  Pi battery: Waveshare UPS HAT (E) on I2C 0x2D
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import lidar_mount  # noqa: E402  LiDAR pose vs car centre (johnny/config/lidar_mount.json)
UPS_POLL_S = 2.
DRIVE_SETUP = Path(__file__).resolve().parents[1] / 'config' / 'drive_setup.json'


def apply_drive_setup(control, path=DRIVE_SETUP):
    """Start from the same motor/servo setup as the ROS base node (johnny/config/drive_setup.json), so the
    Setup panel no longer has to be flipped by hand after every restart. Forward = the LiDAR end (2026-12-02).
    The Setup panel can still change it for the session."""
    try:
        cfg = json.loads(Path(path).read_text())
        control.settings.update(motor1=int(cfg['motor1']), motor2=int(cfg['motor2']), front=int(cfg['front']),
                                rear=int(cfg['rear']), travel=int(cfg['travel_us']),
                                front_center=int(cfg['front_center_us']), rear_center=int(cfg['rear_center_us']))
        print(f'drive setup from {path}: ' + json.dumps(control.settings), flush=True)
    except (OSError, ValueError, KeyError) as exc:
        print(f'WARNING: {path} not applied ({exc}); using the dashboard defaults', flush=True)
TUG_STALE_S = 1.5


def read_tug_status(path, now_wall):
    """(fields, fresh, tug) from the demo's status file. fresh = written in the last TUG_STALE_S and still pulling."""
    try:
        st = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return {}, False, None
    age = now_wall - float(st.get('wall', 0))
    tug = {k: st.get(k) for k in ('phase', 'target_h', 'err_deg', 'throttle', 'steering', 'duty', 'steer_mode',
                                  'hold', 'rearms', 'stopped', 'log')}
    tug['age_s'] = round(age, 1)
    fields = st.get('fields') or {}
    return fields, age < TUG_STALE_S and st.get('phase') != 'stopped', tug


EVENT_ACTIONS = ('start', 'go', 'stop')
DRIVE_ACTIONS = ('arm', 'stop', 'keys', 'heartbeat', 'configure', 'steer', 'hold')

# Same devices as johnny/cameras/start_cameras_wide.sh / start_cameras_fast.sh. Controls are changed live with
# v4l2-ctl while the camera streams; they reset when the camera is unplugged or the camera script restarts.
CAMERAS = {
    'front': '/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Audio_Apr_21_2023-20:00:20-N60-video-index0',
    'rear': '/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Audio_Sep_8_2023-18:48:27-N60-video-index0',
}
# Exposure is in 100 us units. 330 = 33 ms, just under one frame at 30 fps, so manual exposure
# can never lower the frame rate. Auto exposure has no such cap (it dropped to ~25 fps in room light).
CAMERA_LIMITS = dict(exposure=(1, 330), gain=(0, 100), brightness=(0, 255))

# PREVIEW BOOST (2026-11-27, temporary). Display only: ROS topics are unchanged (cameras 30 fps,
# /scan 10 Hz, full range). To revert: CAMERA_PREVIEW_INTERVAL_S = .2 (5 fps) and
# LIDAR_DRAW_MAX_M = 4.5, plus the PREVIEW BOOST constants in page.html.
CAMERA_PREVIEW_INTERVAL_S = .1   # was .2: 10 fps JPEG preview per camera
# Wide cameras (start_cameras_wide.sh, 1280x720) are preferred: the page gets the camera's own JPEG decoded at
# half size (640x360) and re-encoded at quality 70, so Wi-Fi traffic stays small. Their raw orientation is the
# same as the old usb_cam topics, so the page's Rotate buttons keep working. The old /camera topics are only
# shown when no wide frame arrived for WIDE_CAMERA_HOLD_S.
WIDE_CAMERA_HOLD_S = 1.
# Previews are only decoded/encoded while a page is polling that camera (2026-11-29), so the boost costs no
# Pi CPU when nobody watches (e.g. autonomous runs). The first poll after idle gets 503 for ~0.1 s.
CAMERA_VIEWER_HOLD_S = 2.
LIDAR_DRAW_MAX_M = None          # was 4.5; None = everything up to the sensor's range_max


def read_camera(device):
    if not Path(device).exists():
        return None
    out = subprocess.run(['v4l2-ctl', '-d', device, '-C', 'auto_exposure,exposure_time_absolute,gain,brightness'],
                         capture_output=True, text=True, timeout=2)
    if out.returncode:
        return None
    values = {}
    for line in out.stdout.splitlines():
        key, _, rest = line.partition(':')
        if rest.split():
            values[key.strip()] = int(rest.split()[0])
    return dict(auto=values.get('auto_exposure') != 1, exposure=values.get('exposure_time_absolute'),
                gain=values.get('gain'), brightness=values.get('brightness'))


LIDAR_TF_SCRIPT = Path(__file__).resolve().parents[1] / 'start_lidar_tf.sh'


def set_lidar_yaw(data, config=None):
    """Dashboard LiDAR rotation (2026-12-11): {'yaw_deg': number} = the LiDAR's mounting yaw on the car, absolute,
    degrees, + = turned left (CCW). Validated, then saved as yaw_rad in johnny/config/lidar_mount.json: the one
    source for the dashboard car-frame view AND the ROS static TF base_link -> laser (start_lidar_tf.sh).
    Returns the stored yaw in degrees."""
    yaw = data.get('yaw_deg') if isinstance(data, dict) else None
    if isinstance(yaw, bool) or not isinstance(yaw, (int, float)) or not math.isfinite(yaw) or abs(yaw) > 720:
        raise ValueError('yaw_deg must be a number of degrees (-720..720)')
    return math.degrees(lidar_mount.save_yaw(math.radians(yaw), config))


def restart_lidar_tf(logs=None):
    """Restart start_all.sh's lidar_tf (static base_link -> laser) so ROS gets the new yaw. Only if it is running:
    never starts it when the user left the LiDAR off. Returns 'restarted', 'not running' or an error text."""
    logs = Path(logs) if logs else Path.home() / 'logs'
    pid_file = logs / 'lidar_tf.pid'
    try:
        pid = int(pid_file.read_text().strip())
        os.kill(pid, 0)
    except (OSError, ValueError):
        return 'not running'
    try:
        os.killpg(pid, signal.SIGTERM)    # start_all launches it with setsid: pid = process group
    except OSError:
        os.kill(pid, signal.SIGTERM)
    for _ in range(30):
        try:
            os.kill(pid, 0); time.sleep(.1)
        except OSError:
            break
    with open(logs / 'lidar_tf.log', 'ab') as log:
        proc = subprocess.Popen(['bash', str(LIDAR_TF_SCRIPT)], stdout=log, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True)
    pid_file.write_text(f'{proc.pid}\n')
    return 'restarted'


def set_camera(data):
    name = data.get('camera')
    if name not in CAMERAS:
        raise ValueError('Unknown camera')
    if not isinstance(data.get('auto'), bool):
        raise ValueError('auto must be true or false')
    for key, (low, high) in CAMERA_LIMITS.items():
        v = data.get(key)
        if type(v) is not int or not low <= v <= high:
            raise ValueError(f'{key} must be a whole number {low}..{high}')
    device = CAMERAS[name]
    if not Path(device).exists():
        raise ValueError(f'{name} camera is not connected')
    base = ['v4l2-ctl', '-d', device]
    steps = ([base + ['-c', 'auto_exposure=0']] if data['auto'] else
             [base + ['-c', 'auto_exposure=1'], base + ['-c', f"exposure_time_absolute={data['exposure']}"]])
    steps.append(base + ['-c', f"gain={data['gain']}", '-c', f"brightness={data['brightness']}"])
    for cmd in steps:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=2)
        if out.returncode:
            raise ValueError('v4l2-ctl: ' + (out.stderr.strip() or 'failed'))
    return read_camera(device)

PAGE = (Path(__file__).with_name('page.html')).read_text(encoding='utf-8')


def apply_drive_command(drive, data, sequences):
    sequence, client = data.get('sequence'), data.get('client')
    if type(sequence) is not int or not 0 < sequence < 2**53 or not isinstance(client, str) or not 8 <= len(client) <= 100:
        raise ValueError('Invalid command sequence or browser identifier')
    with drive.lock:
        previous = sequences.get(client, 0)
        if data['action'] != 'stop' and sequence <= previous:
            raise ValueError('Out-of-order control command ignored')
        if client not in sequences and len(sequences) >= 128:
            raise ValueError('Too many browser sessions; reload the server')
        sequences[client] = max(sequence, previous)
        drive.command(data)


def main():
    import rclpy
    import cv2
    import numpy as np
    from cv_bridge import CvBridge
    from sensor_msgs.msg import CompressedImage, Image, LaserScan
    from rclpy.qos import qos_profile_sensor_data

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', default='/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_0671FF575251717867104619-if02')
    parser.add_argument('--http-port', type=int, default=8006)
    parser.add_argument('--enable-drive', action='store_true', help='Enable the WASD controller; starts disarmed')
    parser.add_argument('--demo', action='store_true', help='Simulated board (implies --enable-drive); never opens the Nucleo port')
    parser.add_argument('--tug-status', metavar='FILE',
                        help='Show the tug demo from its status file (~/tug_status.json); never opens the Nucleo port')
    parser.add_argument('--drive-dir', default=str(PACKAGE / 'wasd_demo'))
    args = parser.parse_args()
    if args.demo:
        args.enable_drive = True
    if args.tug_status:
        args.enable_drive = False
    cfg = {}
    try:
        cfg = json.loads((Path.home()/'robot_nav_calibration.json').read_text())
    except (OSError, ValueError):
        pass
    lock = threading.Lock()
    stop = threading.Event()
    shared = dict(fields={}, board_at=0., serial_error='Waiting for board', scan=None, cameras={}, camctl={}, wide_at={}, viewed={},
                  ups=None, ups_at=0., ups_error='Waiting for UPS HAT', tug=None)
    token = secrets.token_urlsafe(32)
    drive = None
    drive_worker = None
    drive_sequences = {}
    rclpy.init()
    node = rclpy.create_node('car_dashboard_drive')
    bridge = CvBridge()

    def image_cb(msg, name):
        now = time.monotonic()
        with lock:
            previous = shared['cameras'].get(name)
            wide_recent = now-shared['wide_at'].get(name, -1e9) < WIDE_CAMERA_HOLD_S
            watched = now-shared['viewed'].get(name, -1e9) < CAMERA_VIEWER_HOLD_S
        if not watched or wide_recent or (previous and now-previous[0] < CAMERA_PREVIEW_INTERVAL_S):
            return
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if not -.1 <= node.get_clock().now().nanoseconds/1e9-stamp <= 1.:
            return
        try:
            ok, jpeg = cv2.imencode('.jpg', bridge.imgmsg_to_cv2(msg, 'bgr8'), [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                with lock:
                    shared['cameras'][name] = (now, jpeg.tobytes())
        except Exception as exc:
            node.get_logger().warning('Camera conversion: '+str(exc))

    def wide_cb(msg, name):
        now = time.monotonic()
        with lock:
            previous = shared['cameras'].get(name)
            watched = now-shared['viewed'].get(name, -1e9) < CAMERA_VIEWER_HOLD_S
        if not watched:
            with lock:  # keep marking the wide camera as present so the old topic stays suppressed
                shared['wide_at'][name] = now
            return
        if previous and now-previous[0] < CAMERA_PREVIEW_INTERVAL_S:
            return
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if not -.1 <= node.get_clock().now().nanoseconds/1e9-stamp <= 1.:
            return
        try:
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
            ok, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70]) if img is not None else (False, None)
            if ok:
                with lock:
                    shared['cameras'][name] = (now, jpeg.tobytes())
                    shared['wide_at'][name] = now
        except Exception as exc:
            node.get_logger().warning('Wide camera conversion: '+str(exc))

    try:
        mount_ref = [lidar_mount.load()]   # a list so the /lidar POST can swap in a new yaw live
    except (OSError, ValueError, KeyError) as exc:
        mount_ref = [None]
        print('LiDAR mount config not loaded, showing the raw laser frame:', exc, flush=True)

    # Grass-dot filter view (2026-12-11): while scan_filter_node publishes /scan_filtered, each raw scan is drawn
    # once its filtered copy (same stamp) is here, with the returns the filter removed sent separately (red).
    filt = dict(at=-9., raw={}, out={})

    def scan_cb(msg):
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if not -.1 <= node.get_clock().now().nanoseconds/1e9-stamp <= .6:
            return
        if time.monotonic()-filt['at'] < 1.:
            key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            out = filt['out'].pop(key, None)
            if out is None:
                filt['raw'] = {key: msg}
                return
            return draw_scan(msg, out)
        draw_scan(msg, None)

    def filtered_cb(msg):
        filt['at'] = time.monotonic()
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        raw = filt['raw'].pop(key, None)
        if raw is None:
            filt['out'] = {key: msg.ranges}
            return
        draw_scan(raw, msg.ranges)

    def draw_scan(msg, kept_ranges):
        mount = mount_ref[0]
        car = mount is not None and mount['frame'] == msg.header.frame_id
        mounted = not car and cfg.get('laser_frame') == msg.header.frame_id and 'laser_yaw_rad' in cfg
        yaw = float(cfg['laser_yaw_rad']) if mounted else 0.
        points, removed = [], ([] if kept_ranges is not None else None)
        filtered = kept_ranges is not None and len(kept_ranges) == len(msg.ranges)
        for i in range(0, len(msg.ranges), max(1, math.ceil(len(msg.ranges)/720))):
            radius = msg.ranges[i]
            if math.isfinite(radius) and msg.range_min < radius < min(msg.range_max, LIDAR_DRAW_MAX_M or msg.range_max):
                angle = msg.angle_min+i*msg.angle_increment
                xy = ([round(v, 3) for v in lidar_mount.to_base(mount, radius, angle)] if car else
                      [radius*math.cos(angle+yaw), radius*math.sin(angle+yaw)])
                (removed if filtered and not math.isfinite(kept_ranges[i]) else points).append(xy)
        label = ('Car frame · dot = car centre' if car else
                 'Saved mounting yaw · forward up' if mounted else 'Raw laser frame · +X up')
        lidar_at = [mount['x'], mount['y'], round(math.degrees(mount['yaw']), 1)] if car else None
        with lock:
            shared['scan'] = (time.monotonic(), points, label, lidar_at, removed)

    subs = [node.create_subscription(Image, '/camera/image_raw', lambda m: image_cb(m, 'front'), qos_profile_sensor_data),
            node.create_subscription(Image, '/camera/rear/image_raw', lambda m: image_cb(m, 'rear'), qos_profile_sensor_data),
            node.create_subscription(CompressedImage, '/camera_wide/front/image_raw/compressed',
                                     lambda m: wide_cb(m, 'front'), qos_profile_sensor_data),
            node.create_subscription(CompressedImage, '/camera_wide/rear/image_raw/compressed',
                                     lambda m: wide_cb(m, 'rear'), qos_profile_sensor_data),
            node.create_subscription(LaserScan, '/scan', scan_cb, qos_profile_sensor_data),
            node.create_subscription(LaserScan, '/scan_filtered', filtered_cb, qos_profile_sensor_data)]

    # Car roll/pitch for the LiDAR ground-ring cut (scan_filter_node, 2026-12-11): the dashboard owns the serial port
    # here, so it publishes what base_node publishes in the ROS stack. x = roll R, y = pitch P, degrees as the board sends.
    from geometry_msgs.msg import Vector3Stamped
    tilt_pub = node.create_publisher(Vector3Stamped, '/imu/tilt', 10)

    def publish_tilt():
        try:
            if drive is not None:
                snap = drive.snapshot()
                f, ok = snap['fields'], snap['fresh']
            else:
                with lock:
                    f, ok = dict(shared['fields']), bool(shared['board_at'] and time.monotonic()-shared['board_at'] < 1.)
            if not ok or f.get('VALID') != '1':
                return
            m = Vector3Stamped()
            m.header.stamp, m.header.frame_id = node.get_clock().now().to_msg(), 'base_link'
            m.vector.x, m.vector.y = float(f['R']), float(f['P'])
            tilt_pub.publish(m)
        except (KeyError, ValueError, TypeError):
            pass
    node.create_timer(0.1, publish_tilt)

    def receive_board():
        import serial
        while not stop.is_set():
            try:
                with serial.Serial(args.port, 115200, timeout=.3, exclusive=True) as link:
                    while not stop.is_set():
                        line = link.readline(2048).decode('ascii', errors='replace').strip()
                        if not line.startswith('H='):
                            continue
                        fields = dict(item.split('=', 1) for item in line.split() if '=' in item)
                        with lock:
                            shared.update(fields=fields, board_at=time.monotonic(), serial_error='')
            except (serial.SerialException, OSError) as exc:
                with lock:
                    shared['serial_error'] = 'Board connection: '+str(exc)+'. Stop WASD/navigation before opening this viewer.'
                stop.wait(2.)

    def receive_tug():
        while not stop.is_set():
            fields, fresh, tug = read_tug_status(Path(args.tug_status).expanduser(), time.time())
            with lock:
                shared.update(fields=fields, tug=tug, serial_error='' if fresh else
                              'Tug demo not running (no fresh ' + args.tug_status + ')' if tug is None or
                              tug.get('phase') != 'stopped' else 'Tug demo stopped: ' + str(tug.get('stopped')))
                if fresh:
                    shared['board_at'] = time.monotonic()
            stop.wait(.1)

    def poll_camera_controls():
        while not stop.is_set():
            values = {}
            for name, device in CAMERAS.items():
                try:
                    values[name] = read_camera(device)
                except (OSError, subprocess.SubprocessError, ValueError):
                    values[name] = None
            with lock:
                shared['camctl'] = values
            stop.wait(2.)
    threading.Thread(target=poll_camera_controls, daemon=True).start()

    def poll_ups():
        bus = None
        while not stop.is_set():
            try:
                if bus is None:
                    bus = ups_status.open_bus(1)
                reading = ups_status.read_ups(bus)
                with lock:
                    shared.update(ups=reading, ups_at=time.monotonic(), ups_error='')
            except Exception as exc:  # missing smbus, no /dev/i2c-1, HAT not answering...
                with lock:
                    shared['ups_error'] = f'UPS HAT not readable: {type(exc).__name__}: {exc}'
                if bus is not None:
                    try:
                        bus.close()
                    except Exception:
                        pass
                    bus = None
            stop.wait(UPS_POLL_S)
    threading.Thread(target=poll_ups, daemon=True).start()

    class Handler(BaseHTTPRequestHandler):
        def drive_access(self):
            host = self.headers.get('Host', '')
            return (bool(re.fullmatch(r'(?:127\.0\.0\.1|localhost)(?::[0-9]{1,5})?', host))
                    and self.headers.get('Origin', 'http://'+host) == 'http://'+host
                    and secrets.compare_digest(self.headers.get('X-Sensor-Token', ''), token))

        def send(self, code, mime, payload):
            self.send_response(code)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(payload)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('X-Frame-Options', 'DENY')
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            data = None
            if self.path == '/camera':
                return self.camera_post()
            if self.path == '/event':
                return self.event_post()
            if self.path == '/lidar':
                return self.lidar_post()
            if self.path != '/drive' or drive is None or not self.drive_access():
                code, value = 403, {'error': 'Drive access denied'}
            else:
                try:
                    self.connection.settimeout(1.)
                    length = int(self.headers.get('Content-Length', '0'))
                    if not 0 < length <= 2048:
                        raise ValueError('Invalid request size')
                    data = json.loads(self.rfile.read(length))
                    if not isinstance(data, dict) or data.get('action') not in DRIVE_ACTIONS:
                        raise ValueError('Invalid drive command')
                    apply_drive_command(drive, data, drive_sequences)
                    code, value = 200, drive.snapshot()
                except (ValueError, TypeError, OSError) as exc:
                    code, value = 400, {'error': str(exc)}
            # Log everything except the high-rate key/heartbeat traffic (no token is logged).
            action = data.get('action') if isinstance(data, dict) else None
            if action not in ('keys', 'heartbeat') or code != 200:
                detail = {k: v for k, v in data.items() if k not in ('client', 'sequence')} if isinstance(data, dict) else {}
                print(time.strftime('%H:%M:%S'), 'POST /drive', code, json.dumps(detail),
                      value.get('error', '') if code != 200 else 'settings=' + json.dumps(value.get('settings')), flush=True)
            self.send(code, 'application/json', json.dumps(value).encode())

        def event_post(self):
            data = None
            if runner is None or not self.drive_access():
                code, value = 403, {'error': 'Event access denied'}
            else:
                try:
                    self.connection.settimeout(1.)
                    length = int(self.headers.get('Content-Length', '0'))
                    if not 0 < length <= 1024:
                        raise ValueError('Invalid request size')
                    data = json.loads(self.rfile.read(length))
                    if not isinstance(data, dict) or data.get('action') not in EVENT_ACTIONS:
                        raise ValueError('Invalid event command')
                    if data['action'] == 'start':
                        runner.start(data.get('event'), data.get('settings') or {})
                    elif data['action'] == 'go':
                        runner.go()
                    else:   # stop can take seconds (programs disarm on Ctrl+C): do it off the request thread
                        threading.Thread(target=runner.stop, args=(str(data.get('reason') or 'Stop pressed')[:80],),
                                         daemon=True).start()
                    code, value = 200, runner.snapshot()
                except (ValueError, TypeError, OSError) as exc:
                    code, value = 400, {'error': str(exc)}
            print(time.strftime('%H:%M:%S'), 'POST /event', code,
                  json.dumps({k: v for k, v in data.items()}) if isinstance(data, dict) else '',
                  value.get('error', ''), flush=True)
            self.send(code, 'application/json', json.dumps(value).encode())

        def lidar_post(self):
            data = None
            if not self.drive_access():   # same host/origin/token check as driving
                code, value = 403, {'error': 'LiDAR access denied'}
            else:
                try:
                    self.connection.settimeout(1.)
                    length = int(self.headers.get('Content-Length', '0'))
                    if not 0 < length <= 256:
                        raise ValueError('Invalid request size')
                    data = json.loads(self.rfile.read(length))
                    yaw_deg = set_lidar_yaw(data)
                    try:
                        mount_ref[0] = lidar_mount.load()
                    except (OSError, ValueError, KeyError):
                        pass
                    code, value = 200, {'yaw_deg': round(yaw_deg, 2), 'tf': restart_lidar_tf()}
                except (ValueError, TypeError, OSError) as exc:
                    code, value = 400, {'error': str(exc)}
            print(time.strftime('%H:%M:%S'), 'POST /lidar', code, json.dumps(data) if isinstance(data, dict) else '',
                  json.dumps(value), flush=True)
            self.send(code, 'application/json', json.dumps(value).encode())

        def camera_post(self):
            data = None
            if not self.drive_access():   # same host/origin/token check as driving
                code, value = 403, {'error': 'Camera access denied'}
            else:
                try:
                    self.connection.settimeout(1.)
                    length = int(self.headers.get('Content-Length', '0'))
                    if not 0 < length <= 512:
                        raise ValueError('Invalid request size')
                    data = json.loads(self.rfile.read(length))
                    if not isinstance(data, dict):
                        raise ValueError('Invalid camera command')
                    readback = set_camera(data)
                    with lock:
                        shared['camctl'][data['camera']] = readback
                    code, value = 200, {'camera': data['camera'], 'controls': readback}
                except (ValueError, TypeError, OSError, subprocess.SubprocessError) as exc:
                    code, value = 400, {'error': str(exc)}
            print(time.strftime('%H:%M:%S'), 'POST /camera', code,
                  json.dumps(data) if isinstance(data, dict) else '', value.get('error', ''), flush=True)
            self.send(code, 'application/json', json.dumps(value).encode())

        def log_message(self, *unused):
            pass

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == '/':
                return self.send(200, 'text/html; charset=utf-8', PAGE.encode())
            if not secrets.compare_digest(self.headers.get('X-Sensor-Token', ''), token):
                return self.send(401, 'text/plain', b'Access denied')
            now = time.monotonic()
            with lock:
                if path == '/state':
                    event = None
                    if runner is not None:
                        runner.touch()          # the page's poll is the event lease
                        event = runner.snapshot()
                    if event and event['event'] == 'tug':
                        f, tug_fresh, tug = read_tug_status(Path.home() / 'tug_status.json', time.time())
                        shared.update(fields=f, tug=tug)
                        if tug_fresh:
                            shared['board_at'] = now
                    elif event:
                        shared['tug'] = None
                    fields = shared['fields'].copy()
                    fresh = bool(shared['board_at'] and now-shared['board_at'] < 1.5)
                    drive_status = drive.snapshot() if drive is not None else None
                    if drive_status is not None:
                        fields = drive_status['fields']
                        fresh = drive_status['fresh']
                    payload = json.dumps(dict(
                        drive=drive_status, fields=fields, board_fresh=fresh, tug=shared['tug'], event=event,
                        imu_valid=fresh and fields.get('VALID') == '1',
                        camctl=shared['camctl'], camera_limits=CAMERA_LIMITS,
                        pi_battery=shared['ups'] if now-shared['ups_at'] < 3*UPS_POLL_S else None,
                        pi_battery_error=shared['ups_error'],
                        serial_error=drive_status['error'] if drive_status else
                        ('' if event and event['phase'] != 'idle' else shared['serial_error']))).encode()
                    code, mime = 200, 'application/json'
                elif path == '/scan':  # polled on its own by the page (~10 Hz)
                    scan = shared['scan']
                    scan_fresh = bool(scan and now-scan[0] < .8)
                    payload = json.dumps(dict(fresh=scan_fresh, points=scan[1] if scan_fresh else [],
                                              frame_label=scan[2] if scan else 'Waiting for scan',
                                              car_frame=bool(scan and scan[3]), lidar_at=scan[3] if scan else None,
                                              removed=scan[4] if scan_fresh else None)).encode()
                    code, mime = 200, 'application/json'
                else:
                    frame = shared['cameras'].get(path[1:-4]) if path in ('/front.jpg', '/rear.jpg') else None
                    if path in ('/front.jpg', '/rear.jpg'):
                        shared['viewed'][path[1:-4]] = now
                    code, mime, payload = ((200, 'image/jpeg', frame[1]) if frame and now-frame[0] < 1.2
                                           else (503, 'text/plain', b'No fresh image'))
            self.send(code, mime, payload)

    server = ThreadingHTTPServer(('127.0.0.1', args.http_port), Handler)
    runner = None
    if args.enable_drive:
        sys.path.insert(0, str(Path(args.drive_dir).resolve()))
        from dashboard import Bridge
        from heading_hold_bridge import make_hold_bridge  # adds the page's heading-hold toggle (off by default)
        from event_runner import EventRunner
        HoldBridge = make_hold_bridge(Bridge)

        def open_drive(tries=1):
            nonlocal drive, drive_worker
            for k in range(tries):
                try:
                    d = HoldBridge(port=None if args.demo else args.port, demo=args.demo,
                                   command_interval=.04, steering_response_s=.06)  # FW9 drops bytes at 50 Hz; 25 Hz clean (2026-11-30)
                    break
                except Exception as exc:
                    if k == tries - 1:
                        raise
                    print('drive bridge: port not free yet (' + str(exc) + '), retrying', flush=True)
                    time.sleep(1.)
            apply_drive_setup(d.control)
            drive_sequences.clear()
            drive_worker = threading.Thread(target=d.run, daemon=True)
            drive_worker.start()
            drive = d

        def release_drive():
            # The Bridge's run() disarms (3 stop frames) and closes the port when 'closed' is set.
            nonlocal drive, drive_worker
            d, w = drive, drive_worker
            drive = None
            if d is not None:
                with d.lock:
                    d.stop('Handed to an event program')
                d.closed.set()
                if w is not None:
                    w.join(timeout=3.)
            print('drive bridge: serial port released for an event', flush=True)

        def reopen_drive():
            try:
                open_drive(tries=10)
                print('drive bridge: serial port back (teleop)', flush=True)
            except Exception as exc:
                with lock:
                    shared['serial_error'] = 'Teleop could not reopen the board port: ' + str(exc) + \
                        '. Restart the dashboard (stop_all.sh, start_all.sh).'
        try:
            open_drive()
        except Exception:
            server.server_close()
            node.destroy_node()
            rclpy.try_shutdown()
            raise
        runner = EventRunner(release_drive, reopen_drive, demo=args.demo)
    elif args.tug_status:
        threading.Thread(target=receive_tug, daemon=True).start()
    else:
        threading.Thread(target=receive_board, daemon=True).start()
    threading.Thread(target=server.serve_forever, daemon=True).start()
    mode = 'TUG VIEW (reads ' + args.tug_status + ')' if args.tug_status else \
        'DEMO (simulated motors)' if args.demo else 'DRIVE (starts disarmed)' if drive else 'SENSORS ONLY'
    print(f'{mode} http://127.0.0.1:{args.http_port}/#token={token}', flush=True)
    print('WASD enabled; starts disarmed. Key release stops movement while armed; leaving page stops and disarms. '
          'No automatic obstacle stopping.' if drive else
          'Nucleo port left free for the tug demo.' if args.tug_status else
          'Receive-only Nucleo connection. Start camera and LiDAR drivers separately.', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if runner is not None:
            runner.stop('dashboard shutting down')
        if drive is not None:
            drive.closed.set()
            drive_worker.join(timeout=3.)
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
