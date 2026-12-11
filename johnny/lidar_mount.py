#!/usr/bin/env python3
"""LiDAR mounting pose (johnny/dev): one place for the dashboard and the ROS static transform.

Reads johnny/config/lidar_mount.json. base_link = the car's geometric centre (x forward, y left, z up).
    python3 lidar_mount.py         # prints static_transform_publisher arguments (used by start_lidar_tf.sh)
"""
import json
import math
from pathlib import Path

CONFIG = Path(__file__).resolve().parent / 'config' / 'lidar_mount.json'


def load():
    m = json.loads(CONFIG.read_text())
    yaw = m.get('yaw_rad')
    if yaw is None:  # keep the orientation the dashboard already used
        try:
            cal = json.loads((Path.home() / 'robot_nav_calibration.json').read_text())
            yaw = float(cal['laser_yaw_rad']) if cal.get('laser_frame', m['frame']) == m['frame'] else 0.
        except (OSError, ValueError, KeyError):
            yaw = 0.
    return dict(frame=m['frame'], x=float(m['x_m']), y=float(m['y_m']), z=float(m['z_m']),
                roll=math.pi if m.get('upside_down') else 0., yaw=float(yaw))


def save_yaw(yaw_rad, config=None):
    """Write yaw_rad (radians, about z, + = LiDAR turned left/CCW on the car) into lidar_mount.json, keeping
    every other key. Atomic (temp file + rename) so a reader never sees half a file. Returns the stored value."""
    path = Path(config) if config else CONFIG
    m = json.loads(path.read_text())
    yaw = math.atan2(math.sin(yaw_rad), math.cos(yaw_rad))    # wrap to (-pi, pi]
    m['yaw_rad'] = round(yaw, 6)
    tmp = path.with_suffix('.json.tmp')
    tmp.write_text(json.dumps(m, indent=2) + '\n')
    tmp.replace(path)
    return m['yaw_rad']


def to_base(m, r, angle):
    """One scan return (range, angle in the laser frame) -> (x, y) in base_link. Same maths as the TF:
    p_base = t + Rz(yaw) Rx(roll) p_laser."""
    lx, ly = r * math.cos(angle), r * math.sin(angle)
    if m['roll']:
        ly = -ly
    c, s = math.cos(m['yaw']), math.sin(m['yaw'])
    return m['x'] + c * lx - s * ly, m['y'] + s * lx + c * ly


if __name__ == '__main__':
    m = load()
    print(f"--x {m['x']} --y {m['y']} --z {m['z']} --roll {m['roll']} --pitch 0 --yaw {m['yaw']} "
          f"--frame-id base_link --child-frame-id {m['frame']}")
