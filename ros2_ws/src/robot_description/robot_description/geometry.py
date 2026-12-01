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
    if geometry.get('steering_lock_angle_deg') is not None:
        lock_angle(geometry)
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
    value = geometry.get('steering_lock_angle_deg')
    if value is None:
        raise UnmeasuredGeometry('UNMEASURED_LOCK_ANGLE: steering_lock_angle_deg is null; MPPI remains disabled. Enter the measured symmetric opposite-phase wheel lock in the shared config/robot_geometry.json.')
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not 0 < value < 90:
        raise ValueError('steering_lock_angle_deg must be finite and strictly between 0 and 90 degrees')
    return math.radians(value)

def turning_radius(geometry):
    # Symmetric opposite-phase four-wheel steering: effective wheelbase L/2.
    return geometry['wheelbase_m'] / (2 * math.tan(lock_angle(geometry)))


def steering_joint_limit(geometry, pivot_y):
    """Ideal inner-wheel angle derived from equivalent axle lock and CAD kingpin.

    The turning-circle measurement supplies a virtual bicycle angle, not four
    individually measured knuckle angles. This is a rolling-model conversion.
    """
    radius=turning_radius(geometry)
    return math.atan2(geometry['wheelbase_m']/2,radius-abs(pivot_y))


def sha256(path):
    path = Path(path)
    payload = path.read_bytes()
    if path.suffix.lower() == '.json':
        # Git LF/CRLF and JSON formatting must not invalidate a Linux scene.
        payload = json.dumps(json.loads(payload.decode('utf-8-sig')), sort_keys=True,
                             separators=(',', ':'), allow_nan=False).encode('utf-8')
    return hashlib.sha256(payload).hexdigest()
