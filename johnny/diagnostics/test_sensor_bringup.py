"""Offline tests for sensor_bringup.py (no ROS): fake scans, images and start-script text.

    python -m pytest johnny/diagnostics/test_sensor_bringup.py
"""
import math
import unittest

import sensor_bringup as sb

LIDAR_TEXT = 'exec ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_OLD-if00-port0 serial_baudrate:=460800\n'
CAMERA_TEXT = ('FRONT=/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Audio_Apr_21_2023-20:00:20-N60-video-index0\n'
               'REAR=/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Audio_Sep_8_2023-18:48:27-N60-video-index0\n')
# lidar_mount.json today: x 0.1397, upside down (roll pi, mirrors y), yaw 0
MOUNT = dict(frame='laser', x=.1397, y=0., z=.1626, roll=math.pi, yaw=0.)


def scan_with_box(car_bearing_deg, dist, mount=MOUNT, n=720, width_deg=6.):
    """A 360 deg scan (raw laser frame, -pi..pi) with only a small object at car-frame bearing/distance from the LiDAR."""
    inc = 2 * math.pi / n
    ranges = [math.inf] * n
    for i in range(n):
        raw = -math.pi + i * inc
        x, y = sb.lidar_mount.to_base(mount, 1., raw)
        b = math.degrees(math.atan2(y - mount['y'], x - mount['x']))
        if abs((b - car_bearing_deg + 180) % 360 - 180) <= width_deg / 2:
            ranges[i] = dist
    return sb.scan_points(ranges, -math.pi, inc, .05, 12., mount)


class Devices(unittest.TestCase):
    def test_configured_paths_from_the_start_scripts(self):
        p = sb.configured_paths(LIDAR_TEXT, CAMERA_TEXT)
        self.assertTrue(p['lidar'].endswith('Controller_OLD-if00-port0'))
        self.assertIn('Apr_21_2023', p['front']);self.assertIn('Sep_8_2023', p['rear'])

    def test_real_scripts_parse(self):
        p = sb.configured_paths(sb.LIDAR_SCRIPT.read_text(), sb.CAMERA_SCRIPT.read_text())
        self.assertTrue(all(p.values()), p)

    def test_replacement_unit_with_a_new_serial_fails_and_names_the_candidate(self):
        p = sb.configured_paths(LIDAR_TEXT, CAMERA_TEXT)
        new = '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_NEW-if00-port0'
        ok, text = sb.device_check('lidar', p['lidar'], [new], 'lidar')
        self.assertFalse(ok);self.assertIn(new, text);self.assertIn('start_lidar.sh', text)
        ok, text = sb.device_check('lidar', p['lidar'], [p['lidar']], 'lidar')
        self.assertTrue(ok)

    def test_cameras_missing_list_video_index0_only(self):
        p = sb.configured_paths(LIDAR_TEXT, CAMERA_TEXT)
        present = ['/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Audio_Dec_1_2026-N60-video-index0',
                   '/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Audio_Dec_1_2026-N60-video-index1']
        ok, text = sb.device_check('camera front', p['front'], present, 'camera')
        self.assertFalse(ok);self.assertIn('video-index0', text);self.assertNotIn('video-index1', text)
        self.assertIn('unplug one camera', text)


class Lidar(unittest.TestCase):
    def test_rate_and_valid_share(self):
        self.assertAlmostEqual(sb.rate_hz([0., .1, .2, .3, .4]), 10.)
        self.assertEqual(sb.rate_hz([1.]), 0.)
        self.assertAlmostEqual(sb.valid_share([1., math.inf, float('nan'), 2., .01], .05, 12.), .4)
        ok, _ = sb.lidar_check([0, .1, .2, .3], 'laser', .9, 'laser');self.assertTrue(ok)
        ok, text = sb.lidar_check([0, .2, .4], 'laser', .9, 'laser');self.assertFalse(ok);self.assertIn('5.0 Hz', text)
        ok, _ = sb.lidar_check([0, .1, .2], 'lidar_link', .9, 'laser');self.assertFalse(ok)
        ok, _ = sb.lidar_check([0, .1, .2], 'laser', .5, 'laser');self.assertFalse(ok)
        self.assertFalse(sb.lidar_check([], None, 0., 'laser')[0])

    def test_front_box_at_the_tape_distance(self):
        pts = scan_with_box(0., .50)
        self.assertTrue(sb.front_check(pts, .50)[0])
        self.assertTrue(sb.front_check(pts, .54)[0])
        self.assertFalse(sb.front_check(pts, .58)[0])
        self.assertFalse(sb.front_check(scan_with_box(60., .5), .5)[0])   # nothing straight ahead

    def test_left_box_passes_with_the_right_mount(self):
        self.assertTrue(sb.left_check(scan_with_box(90., .5))[0])

    def test_mirrored_mount_is_caught(self):
        # the LiDAR mounted upright while lidar_mount.json says upside down: the box on the left reads on the right
        upright = dict(MOUNT, roll=0.)
        # the raw scan an upright LiDAR gives for a box on the left, read through the (wrong) upside-down config
        n, inc = 720, 2 * math.pi / 720
        ranges = [math.inf] * n
        for i in range(n):
            x, y = sb.lidar_mount.to_base(upright, 1., -math.pi + i * inc)
            b = math.degrees(math.atan2(y, x - upright['x']))
            if abs((b - 90 + 180) % 360 - 180) <= 3:
                ranges[i] = .5
        pts = sb.scan_points(ranges, -math.pi, inc, .05, 12., MOUNT)
        ok, text = sb.left_check(pts)
        self.assertFalse(ok);self.assertIn('mirrored', text)

    def test_tf_matches_the_mount(self):
        t = (MOUNT['x'], 0., MOUNT['z'], -math.pi, 0., 0.)     # roll pi == -pi
        self.assertTrue(sb.tf_check(t, MOUNT)[0])
        self.assertFalse(sb.tf_check((MOUNT['x'], 0., MOUNT['z'], 0., 0., 0.), MOUNT)[0])
        self.assertFalse(sb.tf_check(None, MOUNT)[0])

    def test_rpy_of_a_roll_pi_quaternion(self):
        r, p, y = sb.rpy((1., 0., 0., 0.))
        self.assertAlmostEqual(abs(r), math.pi);self.assertAlmostEqual(p, 0.);self.assertAlmostEqual(y, 0.)


class CamerasAndBase(unittest.TestCase):
    def test_brightness_and_camera_check(self):
        w, h = 64, 48
        grey = bytes([128]) * (w * 3 * h)
        self.assertAlmostEqual(sb.brightness(grey, w * 3, h), 128.)
        self.assertEqual(sb.brightness(b'', 0, 0), 0.)
        stamps = [i / 30 for i in range(30)]
        self.assertTrue(sb.camera_check('front', stamps, 128.)[0])
        self.assertFalse(sb.camera_check('front', stamps, 3.)[0])                 # black (cap on / dead sensor)
        self.assertFalse(sb.camera_check('front', [i / 10 for i in range(10)], 128.)[0])   # 10 Hz
        self.assertFalse(sb.camera_check('rear', [], 0.)[0])

    def test_base_status(self):
        self.assertTrue(sb.base_check({'state': 'DISARMED', 'fw': 'FW9', 'imu_jumps': 0}, .2)[0])
        self.assertFalse(sb.base_check({'state': 'DISARMED'}, 5.)[0])
        self.assertFalse(sb.base_check(None, math.inf)[0])

    def test_never_publishes(self):
        src = sb.Path(sb.__file__).read_text()
        self.assertNotIn('create_publisher', src)
        self.assertNotIn('cmd_vel', src)


if __name__ == '__main__':
    unittest.main()
