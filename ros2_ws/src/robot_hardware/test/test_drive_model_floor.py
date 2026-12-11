import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_hardware.drive_model import DriveModel  # noqa: E402

CONFIG = Path(__file__).resolve().parents[4] / 'johnny' / 'config'


def model(surface):
    return DriveModel(json.loads((CONFIG / 'robot_geometry.json').read_text()),
                      json.loads((CONFIG / 'drive_setup.json').read_text()), surface)


def test_grass_floor_rises_with_steering_lock():
    m = model('grass')
    straight, half, full = (m.throttle_for(.08, d) for d in (0.0, m.lock / 2, m.lock))
    assert math.isclose(straight, .26) and math.isclose(full, .38)
    assert straight < half < full
    assert math.isclose(m.throttle_for(-.08, m.lock), -.38)
    assert m.throttle_for(.0, m.lock) == 0.0


def test_pavement_floor_does_not_change_with_steering():
    m = model('pavement')
    assert m.throttle_for(.08, 0.0) == m.throttle_for(.08, m.lock)
