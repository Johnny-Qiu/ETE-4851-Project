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


def test_grass_floor_is_raised_only_near_full_lock():
    # 12-11 11:15 Johnny: more power only at max steering, never going forward or in a partial turn.
    m = model('grass')
    straight, half, most, near, full = (m.throttle_for(.08, d) for d in (0.0, m.lock / 2, m.lock * .8, m.lock * .9, m.lock))
    assert math.isclose(straight, .26) and math.isclose(half, .26) and math.isclose(most, .26)
    assert math.isclose(near, .50) and math.isclose(full, .50)
    assert math.isclose(m.throttle_for(-.08, m.lock), -.50)
    assert m.throttle_for(.0, m.lock) == 0.0


def test_pavement_floor_does_not_change_with_steering():
    m = model('pavement')
    assert m.throttle_for(.08, 0.0) == m.throttle_for(.08, m.lock)
