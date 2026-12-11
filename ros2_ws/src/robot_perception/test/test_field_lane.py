"""Operator-labelled stationary ramp captures, including retained failures."""
import pytest

from test_lane import CONFIG, REPO_CONFIG, CameraModel, LaneDetector
from robot_perception.lane import cv2

FRAMES = REPO_CONFIG.parent / 'race/frames/20261202'
pytestmark = pytest.mark.skipif(cv2 is None, reason='Requires OpenCV')


def detect(tag, camera):
    image = cv2.imread(str(FRAMES / f'field_{tag}_{camera}.png'))
    assert image is not None
    return LaneDetector(CameraModel.from_config(CONFIG, camera), tile_seams=True).detect(image)


@pytest.mark.parametrize('tag,camera,offset', [
    ('centre', 'front', 0.), ('centre', 'rear', 0.),
    ('measured_left03', 'front', .30), ('measured_left03', 'rear', -.30),
    ('left03', 'front', None), ('left03', 'rear', None),
])
def test_reported_center_and_measured_left(tag, camera, offset):
    result = detect(tag, camera)
    assert result['confidence'] >= .5
    assert result['tape_distance_m'] is None
    if offset is not None:
        assert result['lateral_offset_m'] == pytest.approx(offset, abs=.10)


@pytest.mark.parametrize('camera', ['front', 'rear'])
def test_headlight_clipping_is_lane_lost(camera):
    result = detect('glare_right03', camera)
    assert result['confidence'] == 0.
    assert result['tape_distance_m'] is None


def test_vehicle_occluded_rear_snapshot_is_not_usable():
    assert detect('clear_right03', 'rear')['confidence'] < .5


@pytest.mark.xfail(strict=True, reason='Known field failure: measured right offset under-read; Event 2 seam row remains In progress')
def test_measured_right_offset_regression_still_requires_a_fix():
    result = detect('clear_right03', 'front')
    assert result['confidence'] >= .5
    assert result['lateral_offset_m'] == pytest.approx(-.30, abs=.10)
