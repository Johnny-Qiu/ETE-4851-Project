"""Optional grass actuation and LiDAR reflex for native Trader matches."""
import json
import math
import os
from pathlib import Path
import sys

from robot_description.geometry import load_geometry, load_mount


class Event4Base:
    def __init__(self, root, *, throttle_floor, safety_reflex):
        # The hardware models are pure Python. The sim install need not build the serial driver.
        sys.path.insert(0, str(root / 'ros2_ws/src/robot_hardware'))
        from robot_hardware.drive_model import DriveModel
        from robot_hardware.safety import SafetyReflex

        config = root / 'johnny/config'
        geometry = load_geometry(os.environ.get('E4N_GEOMETRY_FILE') or config / 'robot_geometry.json')   # same pin as event_match
        self.model = DriveModel(geometry, json.loads((config / 'drive_setup.json').read_text()), 'grass')
        # Floor speed = what the car moves at on its minimum grass throttle. Default: the drive table at min_throttle
        # (0.30 m/s for min_moving_throttle_grass 0.21; 0.216 m/s at 0.15). E4N_FLOOR_MPS overrides it, e.g. 0.15 =
        # J35's measured ~0.15 m/s on grass at 20.8 % (2026-12-10 overnight).
        override = os.environ.get('E4N_FLOOR_MPS', '').strip()
        self.floor_mps = (float(override) if override else self.model.speed_for(self.model.min_throttle)) if throttle_floor else None
        self.period_s = 1 / geometry['command_rate_hz']
        mount = load_mount(config / 'lidar_mount.json', Path.home() / 'robot_nav_calibration.json')
        self.scan_frame = mount['frame']
        self.reflex = SafetyReflex(
            dict(x=mount['x_m'], y=mount['y_m'], yaw=mount['resolved_yaw_rad'], roll=mount['upside_down']),
            'grass', creep_mps=0.10,
        ) if safety_reflex else None

    def update_scan(self, now, scan):
        if self.reflex is not None and scan.header.frame_id == self.scan_frame:
            self.reflex.update_scan(now, scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min)

    def apply(self, now, v, w):
        limited_v = v
        if self.reflex is not None and v:
            limited_v = math.copysign(min(abs(v), self.reflex.speed_limit(now, v)), v)
        safety_limited = abs(limited_v) < abs(v)
        safety_stop = safety_limited and v > 0 and limited_v < self.model.min_speed
        if safety_stop or (self.floor_mps is not None and abs(limited_v) < self.model.min_speed):
            return 0.0, 0.0, safety_limited, safety_stop
        if self.floor_mps is not None and abs(limited_v) < self.floor_mps:
            applied_v = math.copysign(self.floor_mps, limited_v)
            # The car steers for the limited request before the throttle floor raises speed.
            return applied_v, w * (applied_v / limited_v), safety_limited, safety_stop
        return limited_v, w, safety_limited, safety_stop
