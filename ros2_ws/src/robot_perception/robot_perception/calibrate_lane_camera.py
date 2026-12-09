"""Check or refit one Event 2 lane camera from stationary ground tape marks."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import stat
import sys
import tempfile
import time

import numpy as np

from .lane import CameraModel, cv2


DISTANCES_M = (1., 2.)
TOLERANCE_M = .05


@dataclass(frozen=True)
class SurveyedMarker:
    ground_xy: tuple[float, float]
    pixel: tuple[float, float]


@dataclass(frozen=True)
class FrameMarkers:
    path: Path
    near_px: tuple[float, float]
    far_px: tuple[float, float]
    offset: SurveyedMarker | None = None

    def markers(self):
        yield SurveyedMarker((DISTANCES_M[0], 0.), self.near_px)
        yield SurveyedMarker((DISTANCES_M[1], 0.), self.far_px)
        if self.offset is not None:
            yield self.offset


@dataclass(frozen=True)
class MarkerCheck:
    frame_path: Path
    distance_m: float
    pixel: tuple[float, float]
    predicted_pixel: tuple[float, float]
    ground_xy: tuple[float, float]
    error_m: float
    lateral_m: float


def assess(model, frames):
    """Compare the annotated pixels with surveyed ground points in travel axes."""
    rows = []
    for frame in frames:
        for marker in frame.markers():
            distance, lateral = marker.ground_xy
            predicted = model.ground_to_pixel(distance, lateral)
            u, v = marker.pixel
            # Rays above the physical horizon cannot reach either marker.
            ground = model.pixel_to_ground(u, v) if v + .5 > model.horizon_row else (math.inf, math.inf)
            error = math.dist(ground, marker.ground_xy)
            rows.append(MarkerCheck(frame.path, distance, marker.pixel, predicted, ground, error, lateral))
    return rows


def fit_model(model, frames):
    """Fit height, pitch and yaw with the existing same-model camera intrinsics."""
    frame = frames[0]
    near_m, far_m = DISTANCES_M
    rays = np.array([(1., (u + .5 - model.w / 2) / model.fx, (v + .5 - model.h / 2) / model.f)
                     for u, v in (frame.near_px, frame.far_px)])
    near_ray, far_ray = rays
    dot = np.dot(near_ray, far_ray)
    if dot <= 0 or frame.near_px[1] <= frame.far_px[1]:
        raise ValueError('The near tape center must appear below the far tape center')

    # The angular separation of the rays is independent of camera rotation.
    # tan(separation) = height * (far - near) / (near * far + height**2).
    tangent = np.linalg.norm(np.cross(near_ray, far_ray)) / dot
    gap = far_m - near_m
    discriminant = gap**2 - 4 * tangent**2 * near_m * far_m
    if tangent <= 0 or discriminant <= 0:
        raise ValueError('The tape sight lines have no solution for this camera model')
    # The lower root is the lens height for a ground vehicle.
    height = 2 * tangent * near_m * far_m / (gap + math.sqrt(discriminant))

    pitches, yaws = [], []
    for distance, ray in zip(DISTANCES_M, rays):
        _, right, down = ray
        vertical = np.linalg.norm(ray) * height / math.hypot(distance, height)
        pitch = math.asin(vertical / math.hypot(1, down)) - math.atan(down)
        forward = math.cos(pitch) - down * math.sin(pitch)
        pitches.append(pitch)
        yaws.append(-math.atan2(right, forward))
    pitch = sum(pitches) / len(pitches)
    yaw = sum(yaws) / len(yaws)
    horizon = model.h / 2 - model.f * math.tan(pitch)
    candidate = CameraModel(model.w, model.h, model.f, horizon, height,
                            focal_x_px=model.fx, yaw_deg=math.degrees(yaw))
    if candidate.v0 >= model.h or any(v < candidate.v0 for _, v in (frame.near_px, frame.far_px)):
        raise ValueError('The fitted horizon leaves a marker outside the lane detector ground region')
    return candidate


def fit_intrinsics(model, frame, height):
    """Fit a no-roll pinhole model at the independently measured lens height."""
    if frame.offset is None or frame.offset.ground_xy[1] == 0.:
        raise ValueError('Intrinsic refit requires a surveyed off-centre marker')
    markers = tuple(frame.markers())
    x, y = np.array([marker.ground_xy for marker in markers]).T
    pixels = np.array([marker.pixel for marker in markers]) - (model.w / 2 - .5, model.h / 2 - .5)

    def residual(angles):
        pitch, yaw = angles
        if max(abs(pitch), abs(yaw)) >= math.pi / 2:
            raise ValueError('Fitted pitch and yaw must face the marked ground')
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        forward, right = cy * x + sy * y, -sy * x + cy * y
        depth = cp * forward + sp * height
        if np.any(depth <= 0):
            raise ValueError('A surveyed marker is behind the fitted camera')
        rays = np.column_stack((right / depth, (cp * height - sp * forward) / depth))
        # The two focal lengths enter linearly once the mount angles are known.
        ray_energy = (rays * rays).sum(axis=0)
        if np.any(ray_energy <= np.finfo(float).eps):
            raise ValueError('Surveyed markers do not constrain both focal lengths')
        focal = (pixels * rays).sum(axis=0) / ray_energy
        return (rays * focal - pixels).ravel(), focal

    angles = np.array([model.pitch, math.radians(model.yaw_deg)])
    steps = np.eye(2) * 1e-6
    for _ in range(40):
        errors, focal = residual(angles)
        slope = np.column_stack([(residual(angles + step)[0] - errors) / 1e-6 for step in steps])
        update, _, rank, values = np.linalg.lstsq(slope, -errors, rcond=1e-7)
        if rank < 2 or values[-1] < 1e-3:
            raise ValueError('Surveyed markers do not constrain pitch and yaw')
        if np.linalg.norm(update) < 1e-8:
            break
        # Backtrack if a full step crosses the camera plane or worsens the fit.
        for scale in (1., .5, .25, .125, .0625, .03125, .015625, .0078125):
            trial = angles + scale * update
            try:
                trial_errors, _ = residual(trial)
            except ValueError:
                continue
            if np.linalg.norm(trial_errors) < np.linalg.norm(errors):
                angles = trial
                break
        else:
            if np.linalg.norm(update) < 1e-6:
                break
            raise ValueError('The intrinsic refit could not converge')
    else:
        raise ValueError('The intrinsic refit could not converge')
    if not np.all(np.isfinite(focal) & (focal > 0.)):
        raise ValueError('The intrinsic refit requires positive focal lengths')
    pitch, yaw = angles
    fx, fy = focal
    horizon = model.h / 2 - fy * math.tan(pitch)
    candidate = CameraModel(model.w, model.h, fy, horizon, height, focal_x_px=fx, yaw_deg=math.degrees(yaw))
    if any(marker.pixel[1] < candidate.v0 for marker in markers):
        raise ValueError('The fitted horizon leaves a marker outside the lane detector ground region')
    return candidate


def read_frame(arguments, model, offset=None):
    image_name, *coordinates = arguments
    path = Path(image_name).expanduser()
    try:
        u1, v1, u2, v2 = map(float, coordinates)
    except ValueError as exc:
        raise ValueError(f'{path}: marker coordinates must be numbers') from exc
    if any(not (0 <= u < model.w and 0 <= v < model.h) for u, v in ((u1, v1), (u2, v2))):
        raise ValueError(f'{path}: marker coordinates must be inside the upright frame')
    if v1 <= v2:
        raise ValueError(f'{path}: the 1 m tape center must appear below the 2 m tape center')
    data = np.fromfile(path, dtype=np.uint8)
    try:
        image = cv2.imdecode(data, cv2.IMREAD_GRAYSCALE) if data.size else None
    except cv2.error as exc:
        raise ValueError(f'{path}: could not read the image') from exc
    if image is None or image.shape != (model.h, model.w):
        raise ValueError(f'{path}: expected an upright {model.w}x{model.h} image')
    if offset is None:
        return FrameMarkers(path, (u1, v1), (u2, v2))
    x, y, u, v = offset
    if not (math.isfinite(x) and x > 0. and math.isfinite(y) and y != 0.):
        raise ValueError('The offset marker needs a positive forward distance and nonzero lateral distance')
    if not (0 <= u < model.w and 0 <= v < model.h) or (u, v) in ((u1, v1), (u2, v2)):
        raise ValueError(f'{path}: mark the distinct off-centre tape position inside the upright frame')
    return FrameMarkers(path, (u1, v1), (u2, v2), SurveyedMarker((x, y), (u, v)))


def print_checks(rows):
    for row in rows:
        u, v = row.pixel
        predicted_u, predicted_v = row.predicted_pixel
        x, y = row.ground_xy
        position = (f'{row.distance_m:g} m' if row.lateral_m == 0.
                    else f'({row.distance_m:g}, {row.lateral_m:+g}) m')
        print(f'  {row.frame_path.name} {position}: '
              f'marked ({u:.2f}, {v:.2f}) px, projected ({predicted_u:.2f}, {predicted_v:.2f}) px, '
              f'marked ground ({x:.3f}, {y:.3f}) m, error {100 * row.error_m:.2f} cm')


def install_model(path, original, camera, model, intrinsic=False):
    """Replace camera_geometry.json atomically; the previous bytes are kept next to it as
    camera_geometry.json.<time>.bak (gitignored, so the Pi checkout stays clean). Returns the backup path."""
    geometry = json.loads(original)
    settings = geometry[camera]
    settings.update(camera_height_m=model.cam_h, horizon_row_px=model.horizon_row, yaw_deg=model.yaw_deg)
    if intrinsic:
        settings.update(focal_x_px=model.fx, focal_y_px=model.f)
    if 'tilt_deg' in settings:
        settings['tilt_deg'] = math.degrees(model.pitch)
    replacement = json.dumps(geometry, indent=2, ensure_ascii=False, allow_nan=False) + '\n'
    mode = stat.S_IMODE(path.stat().st_mode)
    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                         prefix=f'.{path.name}.', delete=False) as scratch:
            temporary_path = Path(scratch.name)
            scratch.write(replacement)
        temporary_path.chmod(mode)
        if path.read_bytes() != original:
            raise ValueError(f'{path} changed during the calibration check; run it again')
        backup = path.with_name(f'{path.name}.{time.strftime("%Y%m%d-%H%M%S")}.bak')
        n = 1
        while backup.exists():
            n += 1
            backup = path.with_name(f'{path.name}.{time.strftime("%Y%m%d-%H%M%S")}-{n}.bak')
        backup.write_bytes(original)
        temporary_path.replace(path)
    finally:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)
    return backup


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config-dir', type=Path, default=Path.home() / 'ETE-4851-Project/johnny/config',
                        help='The lane detector config directory containing camera_geometry.json')
    parser.add_argument('--camera', required=True, choices=('front', 'rear'))
    parser.add_argument('--frame', action='append', required=True, nargs=5,
                        metavar=('IMAGE', 'U_1M', 'V_1M', 'U_2M', 'V_2M'),
                        help='Upright frame and center pixel of each tape mark; a second frame checks the fit')
    parser.add_argument('--lens-height-m', type=float, help='Measured lens height for an intrinsic refit')
    parser.add_argument('--offset-marker', action='append', nargs=4, type=float,
                        metavar=('X_M', 'Y_M', 'U', 'V'),
                        help='Surveyed off-centre ground point and pixel, one per frame in the same order')
    parser.add_argument('--install', action='store_true',
                        help='Install a passing refit instead of only reporting it (keeps a .bak of the old file)')
    args = parser.parse_args(argv)
    path = (args.config_dir.expanduser() / 'camera_geometry.json').resolve()
    try:
        if cv2 is None:
            raise ValueError('OpenCV is required to read the captured frames')
        if len(args.frame) > 2:
            raise ValueError('Provide one or two frames for the selected camera')
        intrinsic = args.lens_height_m is not None
        if intrinsic and not (math.isfinite(args.lens_height_m) and args.lens_height_m > 0.):
            raise ValueError('Measured lens height must be finite and positive')
        if (intrinsic or args.offset_marker) and (not intrinsic or len(args.offset_marker or ()) != len(args.frame)):
            raise ValueError('Provide --lens-height-m and one --offset-marker for each frame together')
        original = path.read_bytes()
        model = CameraModel.from_geometry(json.loads(original), args.camera)
        if not all(math.isfinite(value) and value > 0 for value in (model.f, model.fx, model.cam_h)):
            raise ValueError('Configured focal lengths and lens height must be finite and positive')
        offsets = args.offset_marker or [None] * len(args.frame)
        frames = [read_frame(arguments, model, offset) for arguments, offset in zip(args.frame, offsets)]
        if len(frames) == 2 and frames[0].path.resolve() == frames[1].path.resolve():
            raise ValueError('The optional check frame must be a separate image')
    except (KeyError, OSError, TypeError, ValueError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2

    current = assess(model, frames)
    print(f'{args.camera} current calibration')
    print_checks(current)
    if all(row.error_m <= TOLERANCE_M + 1e-12 for row in current):
        print(f'PASS: {args.camera} existing calibration is within 5 cm')
        return 0
    if all(row.error_m <= TOLERANCE_M + 1e-12 for row in current if row.lateral_m == 0.):
        print(f'FAIL: {args.camera} offset marker exceeds 5 cm, while the 1 m and 2 m marks pass.', file=sys.stderr)
        return 1

    try:
        candidate = (fit_intrinsics(model, frames[0], args.lens_height_m) if intrinsic
                     else fit_model(model, frames))
        fitted = assess(candidate, frames)
        print(f'{args.camera} refit: height {candidate.cam_h:.3f} m, pitch {math.degrees(candidate.pitch):.2f} deg, '
              f'yaw {candidate.yaw_deg:+.2f} deg (right positive), fx/fy {candidate.fx:g}/{candidate.f:g} px')
        print_checks(fitted)
        if len(frames) == 1:
            print('NOTE: one frame fits its own marks almost exactly; check the refit with a second, independently '
                  'read frame before trusting it')
        if not all(row.error_m <= TOLERANCE_M + 1e-12 for row in fitted):
            raise ValueError('A refit marker is more than 5 cm from its surveyed point')
        if args.install:
            backup = install_model(path, original, args.camera, candidate, intrinsic)
            print(f'previous calibration saved as {backup}')
    except (OSError, ValueError, np.linalg.LinAlgError) as exc:
        print(f'FAIL: {args.camera} refit rejected. {exc}', file=sys.stderr)
        return 1

    print(f'PASS: {args.camera} refit {"installed in " + str(path) if args.install else "within 5 cm (preview)"}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
