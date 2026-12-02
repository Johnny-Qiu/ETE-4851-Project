"""Shared camera projection/extrinsics loader, independent of ROS and CoppeliaSim."""
import json
import math
from pathlib import Path


def _finite(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{name} must be finite')
    return float(value)


def load_cameras(geometry_path, mounts_path, robot_geometry_path=None):
    geometry = json.loads(Path(geometry_path).read_text(encoding='utf-8'))
    mounts = json.loads(Path(mounts_path).read_text(encoding='utf-8'))
    w = _finite(geometry['image_width_px'], 'image_width_px')
    h = _finite(geometry['image_height_px'], 'image_height_px')
    f = _finite(geometry['focal_length_px'], 'focal_length_px')
    height = _finite(geometry['camera_height_m'], 'camera_height_m')
    if min(w, h, f, height) <= 0 or w != int(w) or h != int(h):
        raise ValueError('Camera dimensions, focal length and height must be positive')
    cameras = {}
    for label, sign in [('front', 1), ('rear', -1)]:
        mount = mounts[label]
        x = _finite(mount['lens_x_m'], f'{label}.lens_x_m')
        y = _finite(mount['lens_y_m'], f'{label}.lens_y_m')
        horizon = _finite(geometry[label]['horizon_row_px'], f'{label}.horizon_row_px')
        pitch = math.atan2(h / 2 - horizon, f)
        edge = mount['tire_edge_x_m']
        if mount.get('tire_edge_from_wheel_envelope'):
            robot_path = Path(robot_geometry_path) if robot_geometry_path else Path(geometry_path).with_name('robot_geometry.json')
            robot = json.loads(robot_path.read_text(encoding='utf-8'))
            wheelbase = robot['wheelbase_m']
            radius = robot['wheel_radius_m']
            if wheelbase is not None and radius is not None:
                edge = sign * (_finite(wheelbase, 'wheelbase_m') / 2 + _finite(radius, 'wheel_radius_m'))
        gap = None
        if edge is not None:
            edge = _finite(edge, f'{label}.tire_edge_x_m')
            gap = sign * (edge - x)
            if gap < -1e-9:
                raise ValueError(f'{label} lens lies beyond its declared tire edge')
            gap = max(0., gap)
        cameras[label] = {
            'xyz': [x, y, height], 'direction': sign,
            'resolution': [int(w), int(h)], 'focal_length_px': f,
            'horizon_row_px': horizon, 'down_pitch_rad': pitch,
            'horizontal_fov_rad': 2 * math.atan(w / (2 * f)),
            'intrinsics_status': mounts['intrinsics_status'],
            'tire_edge_x_m': edge, 'lens_to_edge_m': gap,
            'reported_lens_to_edge_m': mount.get('reported_lens_to_edge_m'),
            'braking_geometry_ready': gap is not None,
        }
    return cameras


def simulator_camera_matrix(camera, xyz=None):
    """CoppeliaSim camera axes: local Z looks out, local Y is image-up."""
    sign = camera['direction']
    pitch = camera['down_pitch_rad']
    z = [sign * math.cos(pitch), 0., -math.sin(pitch)]
    x = [0., sign, 0.]
    y = [-z[2] * sign, 0., z[0] * sign]
    p = camera['xyz'] if xyz is None else xyz
    return [x[0], y[0], z[0], p[0], x[1], y[1], z[1], p[1], x[2], y[2], z[2], p[2]]


def optical_rpy(camera):
    """ROS optical axes: X image-right, Y image-down, Z looks out."""
    m = simulator_camera_matrix(camera)
    r = [[-m[4*i], -m[4*i+1], m[4*i+2]] for i in range(3)]
    return [math.atan2(r[2][1], r[2][2]),
            math.atan2(-r[2][0], math.hypot(r[0][0], r[1][0])),
            math.atan2(r[1][0], r[0][0])]
