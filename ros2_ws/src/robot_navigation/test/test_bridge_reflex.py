"""Optional base_node LiDAR safety reflex on the CoppeliaSim bridge (2026-12-09, E4N traffic): the sim must clip
/cmd_vel exactly as the car's base_node does (robot_hardware.safety.SafetyReflex, same mount and thresholds)."""
import json
import math
from pathlib import Path
import unittest

from robot_hardware.safety import SafetyReflex
from robot_navigation.bridge_math import ranges_front_only, reflex_limit, reflex_mount

ROOT = Path(__file__).resolve().parents[4]
MOUNT_FILE = ROOT / 'johnny/config/lidar_mount.json'


def sim_mount():
    m = json.loads(MOUNT_FILE.read_text())
    return dict(m, resolved_yaw_rad=0.)   # robot_description.geometry.load_mount with no calibration file


def scan_with_robot_ahead(mount, gap_m, n=360):
    """Simulated scan (as the bridge publishes it) with a flat face gap_m ahead of our bumper, 0.3 m wide."""
    inc = 2 * math.pi / n
    rm = reflex_mount(mount)
    raw = []
    for i in range(n):
        a = -math.pi + i * inc
        # beam direction in base_link (same transform as safety.to_base, at unit range)
        bearing = rm['yaw'] + (-a if rm['roll'] else a)
        c, s = math.cos(bearing), math.sin(bearing)
        face_x = .17 + gap_m          # front_x + gap
        r = 12.
        if c > 1e-6:
            t = (face_x - rm['x']) / c
            if abs(rm['y'] + t * s) <= .15:
                r = t
        raw.append(r)
    return ranges_front_only(raw, -math.pi, inc, mount['resolved_yaw_rad'], mount['upside_down']), -math.pi, inc


class BridgeReflex(unittest.TestCase):
    def test_mount_matches_base_node(self):
        """base_node.load_mount (rclpy-free copy of its rule): x_m, y_m, roll pi when upside_down, laser frame."""
        raw = json.loads(MOUNT_FILE.read_text())
        rm = reflex_mount(sim_mount())
        self.assertEqual((rm['frame'], rm['x'], rm['y'], rm['roll']),
                         (raw['frame'], raw['x_m'], raw['y_m'], math.pi if raw.get('upside_down') else 0.))

    def test_off_passes_the_command_through(self):
        self.assertEqual(reflex_limit(None, 1., .9), (.9, False))

    def test_robot_close_ahead_stops_a_fast_request_but_creep_passes(self):
        m = sim_mount()
        ranges, amin, inc = scan_with_robot_ahead(m, .05)
        for creep, expect_v in ((0., 0.), (.10, .10)):
            r = SafetyReflex(reflex_mount(m), 'grass', creep_mps=creep)
            r.update_scan(10., ranges, amin, inc, .04)
            self.assertAlmostEqual(r.clear_distance, .05, places=2)
            v, stop = reflex_limit(r, 10.05, 1.)
            self.assertLess(v, .2)
            if creep == 0:
                self.assertTrue(stop)
            v, stop = reflex_limit(r, 10.05, .08)       # dock-speed request
            self.assertAlmostEqual(v, .08 if creep else 0., places=6)

    def test_clear_corridor_and_reverse_cap(self):
        m = sim_mount()
        ranges, amin, inc = scan_with_robot_ahead(m, 5.)
        r = SafetyReflex(reflex_mount(m), 'grass', creep_mps=.1)
        r.update_scan(1., ranges, amin, inc, .04)
        self.assertEqual(reflex_limit(r, 1.05, 1.), (1., False))
        self.assertEqual(reflex_limit(r, 1.05, -.8), (-.4, False))   # base_node reverse cap (no rear coverage)
        self.assertEqual(reflex_limit(r, 1.5, 1.), (0., True))       # stale scan (> 0.3 s): no forward motion


class SimBlockedFor(unittest.TestCase):
    """sim_game_inputs car_blocked_for: the bridge's drive/status JSON goes through the car's game_core unchanged."""

    def test_status_json_has_base_node_fields(self):
        from robot_navigation.bridge_math import reflex_status
        st = json.loads(reflex_status('Armed', .31, None, False, math.inf))
        self.assertEqual((st['reason'], st['safety_stop'], st['clear_ahead']), ('Armed', False, None))
        st = json.loads(reflex_status('Armed', 0., 0., True, .04))
        self.assertTrue(st['reason'].startswith('Safety'))      # goal_follower: blocked
        self.assertEqual((st['safety_stop'], st['clear_ahead']), (True, .04))

    def test_held_reflex_stop_becomes_blocked_for_over_5_s(self):
        from robot_bringup.game_core import GameCore
        from robot_navigation.bridge_math import reflex_status
        core = GameCore([])
        t = 100.
        for i in range(140):                                     # 5.6 s of drive/status at 25 Hz, stopped
            core.set_drive_status(t + i * .04, json.loads(reflex_status('Armed', 0., 0., True, .03)))
        self.assertGreater(core.blocked_for(t + 139 * .04), 5.)   # the Trader re-orders its posts
        core.set_drive_status(t + 6., json.loads(reflex_status('Armed', .2, None, False, 2.)))
        self.assertEqual(core.blocked_for(t + 6.), 0.)


if __name__ == '__main__':
    unittest.main()
