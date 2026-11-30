"""Read the shared JSON without filling unmeasured steering values."""
from pathlib import Path
import hashlib
import json
import math


class UnmeasuredGeometry(ValueError):
    pass


def load_geometry(path):
    path = Path(path).expanduser().resolve(strict=True)
    geometry = json.loads(path.read_text(encoding='utf-8-sig'))
    for key in ('wheelbase_m', 'track_width_m', 'wheel_radius_m',
                'wheel_diameter_m', 'mass_kg', 'top_speed_mps_measured',
                'command_rate_hz', 'telemetry_rate_hz'):
        value = geometry.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{key} must be a finite positive value in {path}')
    if not math.isclose(2 * geometry['wheel_radius_m'], geometry['wheel_diameter_m']):
        raise ValueError('Wheel radius and diameter disagree')
    return geometry


def load_mount(path, calibration_path=None):
    mount = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    yaw = mount.get('yaw_rad')
    source = 'lidar_mount.json'
    if yaw is None and calibration_path and Path(calibration_path).expanduser().exists():
        calibration = json.loads(Path(calibration_path).expanduser().read_text())
        yaw = calibration.get('laser_yaw_rad')
        source = 'robot_nav_calibration.json:laser_yaw_rad'
    if yaw is None:
        yaw = 0.0
        source = 'documented lidar_mount.json fallback, not a new measurement'
    values = [mount[k] for k in ('x_m', 'y_m', 'z_m')] + [yaw]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
        raise ValueError('LiDAR mount values must be finite')
    return dict(mount, resolved_yaw_rad=yaw, yaw_source=source)


def lock_angle(geometry):
    values = [geometry.get('max_steer_angle_deg_' + axle) for axle in ('front', 'rear')]
    if any(v is None for v in values):
        raise UnmeasuredGeometry('UNMEASURED_LOCK_ANGLE: front/rear max_steer_angle_deg are null; MPPI remains disabled. Measure lock, then update the shared geometry in coordination with Claude.')
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0 < v < 90 for v in values):
        raise ValueError('Measured front/rear lock angles must be between 0 and 90 degrees')
    return math.radians(min(values))


def turning_radius(geometry):
    # Symmetric opposite-phase four-wheel steering: effective wheelbase L/2.
    return geometry['wheelbase_m'] / (2 * math.tan(lock_angle(geometry)))


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
