"""Offline calibration checks using J19 transcriptions and a synthetic mount."""

import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_perception.calibrate_lane_camera import FrameMarkers, assess, fit_model, main  # noqa: E402
from robot_perception.lane import CameraModel  # noqa: E402

CONFIG = Path(__file__).resolve().parent / 'data' / 'j19_config'  # J19 geometry (pre-J33 mount)


@pytest.mark.parametrize(
    'camera,columns,rows,expected_forward_m',
    [
        ('front', (320., 320.), (187.25, 137.2), (0.99263, 1.97241)),
        ('rear', (319.5, 319.5), (215.5, 165.5), (0.99332, 1.97451)),
    ],
)
def test_j19_recorded_tape_centres(camera, columns, rows, expected_forward_m):
    # test/data/j19_config/camera_geometry.json preserves J19's two measured rows.
    # The rear horizontal marks weren't recorded. Use the optical centre for
    # this range-only check; raw J19 images aren't available in the repo.
    model = CameraModel.from_config(CONFIG, camera)
    frame = FrameMarkers(Path(f'j19-{camera}-recorded-rows'), *zip(columns, rows))
    checks = assess(model, [frame])

    assert [check.ground_xy[0] for check in checks] == pytest.approx(expected_forward_m, abs=0.001)
    assert all(check.error_m < 0.05 for check in checks)
    fitted = fit_model(model, [frame])
    assert fitted.cam_h == pytest.approx(model.cam_h, abs=0.01)
    assert math.degrees(fitted.pitch) == pytest.approx(math.degrees(model.pitch), abs=0.25)


def _frame_args(path, markers, offset_xy=None):
    cv2 = pytest.importorskip('cv2')
    image = np.full((360, 640), 135, np.uint8)
    for u, v in markers:
        cv2.circle(image, (round(u), round(v)), 3, 20, -1)
    encoded, data = cv2.imencode('.png', image)
    assert encoded
    path.write_bytes(data.tobytes())
    args = ['--frame', str(path), *(str(coord) for point in markers[:2] for coord in point)]
    if offset_xy is not None:
        args.extend(['--offset-marker', *(str(coord) for coord in (*offset_xy, *markers[2]))])
    return args


def _config_args(tmp_path):
    cfg = tmp_path / 'camera_geometry.json'
    cfg.write_bytes((CONFIG / cfg.name).read_bytes())
    return cfg, ['--config-dir', str(tmp_path), '--camera', 'front', '--install']


def test_passing_current_model_keeps_config_bytes(tmp_path):
    cfg, args = _config_args(tmp_path)
    original = cfg.read_bytes()
    model = CameraModel.from_config(tmp_path, 'front')
    markers = [model.ground_to_pixel(distance, 0.) for distance in (1., 2.)]

    assert main(args + _frame_args(tmp_path / 'current.png', markers)) == 0
    assert cfg.read_bytes() == original
    assert not list(tmp_path.glob('*.bak'))


@pytest.mark.parametrize('valid_holdout', [True, False])
def test_install_requires_a_passing_holdout_when_provided(tmp_path, valid_holdout):
    cfg, args = _config_args(tmp_path)
    original = cfg.read_bytes()
    model = CameraModel.from_config(tmp_path, 'front')
    changed = CameraModel(model.w, model.h, model.f, 98., 0.235, focal_x_px=model.fx, yaw_deg=6.)
    markers = [changed.ground_to_pixel(distance, 0.) for distance in (1., 2.)]
    holdout = list(markers)
    if not valid_holdout:
        u, v = holdout[1]
        holdout[1] = (u, v + 20.)
    args += _frame_args(tmp_path / 'changed.png', markers)
    args += _frame_args(tmp_path / 'held-out.png', holdout)

    assert main(args) == (0 if valid_holdout else 1)
    backups = list(tmp_path.glob('camera_geometry.json.*.bak'))
    if not valid_holdout:
        assert cfg.read_bytes() == original
        assert not backups
        return

    assert len(backups) == 1 and backups[0].read_bytes() == original   # --install keeps the old calibration
    installed = CameraModel.from_config(tmp_path, 'front')
    assert installed.cam_h == pytest.approx(changed.cam_h, abs=0.001)
    assert installed.horizon_row == pytest.approx(changed.horizon_row, abs=0.1)
    np.testing.assert_allclose([installed.ground_to_pixel(d, 0.) for d in (1., 2.)], markers, atol=0.1)
    assert installed.fx == model.fx
    assert installed.f == model.f
    installed_data, old_data = json.loads(cfg.read_bytes()), json.loads(original)
    assert installed_data['rear'] == old_data['rear']
    assert installed_data['camera_height_m'] == old_data['camera_height_m']


@pytest.mark.parametrize('yaw_deg,valid_holdout', [(0., True), (6., True), (6., False)])
def test_intrinsic_refit_uses_surveyed_height_and_offset(tmp_path, yaw_deg, valid_holdout):
    cfg, args = _config_args(tmp_path)
    original = cfg.read_bytes()
    model = CameraModel.from_config(tmp_path, 'front')
    changed = CameraModel(model.w, model.h, 610., 92., 0.225, focal_x_px=560., yaw_deg=yaw_deg)
    args += ['--lens-height-m', str(changed.cam_h)]
    near_far = [changed.ground_to_pixel(distance, 0.) for distance in (1., 2.)]
    offset = (1., 0.3)
    held_out_offset = (1.5, -0.3)
    holdout_u, holdout_v = changed.ground_to_pixel(*held_out_offset)
    if not valid_holdout:
        holdout_u += 35.
    args += _frame_args(tmp_path / 'intrinsic-fit.png', [*near_far, changed.ground_to_pixel(*offset)], offset)
    args += _frame_args(tmp_path / 'intrinsic-check.png', [*near_far, (holdout_u, holdout_v)], held_out_offset)

    assert main(args) == (0 if valid_holdout else 1)
    if not valid_holdout:
        assert cfg.read_bytes() == original
        return

    installed = CameraModel.from_config(tmp_path, 'front')
    assert installed.fx == pytest.approx(changed.fx, abs=0.01)
    assert installed.f == pytest.approx(changed.f, abs=0.01)
    assert installed.cam_h == changed.cam_h
    assert installed.yaw_deg == pytest.approx(changed.yaw_deg, abs=0.01)
    assert installed.pitch == pytest.approx(changed.pitch, abs=0.001)
    installed_data, old_data = json.loads(cfg.read_bytes()), json.loads(original)
    assert installed_data['rear'] == old_data['rear']
    assert installed_data['focal_x_px'] == old_data['focal_x_px']
    assert installed_data['focal_length_px'] == old_data['focal_length_px']


@pytest.mark.parametrize('lateral_m,code', [(0.3, 1), (0., 2)])
def test_intrinsic_refit_does_not_install_if_only_offset_fails_or_is_degenerate(tmp_path, lateral_m, code):
    cfg, args = _config_args(tmp_path)
    original = cfg.read_bytes()
    model = CameraModel.from_config(tmp_path, 'front')
    markers = [model.ground_to_pixel(distance, 0.) for distance in (1., 2.)]
    markers.append(model.ground_to_pixel(1., 0.45))
    args += ['--lens-height-m', str(model.cam_h)]
    args += _frame_args(tmp_path / 'offset.png', markers, (1., lateral_m))

    assert main(args) == code
    assert cfg.read_bytes() == original

