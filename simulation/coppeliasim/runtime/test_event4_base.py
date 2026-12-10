from pathlib import Path
from types import SimpleNamespace

import pytest

from event4_base import Event4Base


ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize('v', [.05, .08, -.08, -.215])
def test_grass_floor_preserves_the_signed_turn_radius(v):
    model = Event4Base(ROOT, throttle_floor=True, safety_reflex=False)
    speed, yaw, limited, stopped = model.apply(0, v, .2)
    assert abs(speed) == pytest.approx(model.model.speed_for(model.model.min_throttle))   # 0.30 at grass 0.21
    assert yaw / speed == pytest.approx(.2 / v)
    assert not limited and not stopped
    assert model.apply(0, .049, .2) == (0., 0., False, False)
    assert model.apply(0, .4, .2) == (.4, .2, False, False)


def test_reflex_sees_dock_request_before_floor_and_rejects_stale_scan():
    model = Event4Base(ROOT, throttle_floor=True, safety_reflex=True)
    scan = SimpleNamespace(header=SimpleNamespace(frame_id='laser'), ranges=[.09],
                           angle_min=0., angle_increment=.01, range_min=.04)
    assert model.apply(0, .08, 0.) == (0., 0., True, True)
    model.update_scan(0, scan)
    assert model.apply(.01, .08, 0.) == pytest.approx((model.floor_mps, 0., False, False))
    assert model.apply(.01, .8, 0.) == (0., 0., True, True)
    assert model.apply(.4, .08, 0.) == (0., 0., True, True)
    assert model.apply(.4, -.8, 0.) == (-.4, 0., True, False)


def test_reflex_can_run_without_throttle_floor():
    model = Event4Base(ROOT, throttle_floor=False, safety_reflex=True)
    scan = SimpleNamespace(header=SimpleNamespace(frame_id='laser'), ranges=[.09],
                           angle_min=0., angle_increment=.01, range_min=.04)
    model.update_scan(0, scan)
    assert model.apply(.01, .08, 0.) == (.08, 0., False, False)


def test_floor_speed_env_override(monkeypatch):
    monkeypatch.setenv('E4N_FLOOR_MPS', '0.15')
    model = Event4Base(ROOT, throttle_floor=True, safety_reflex=False)
    assert model.floor_mps == pytest.approx(.15)
    speed, yaw, _, _ = model.apply(0, .08, .2)
    assert speed == pytest.approx(.15) and yaw / speed == pytest.approx(.2 / .08)
    monkeypatch.delenv('E4N_FLOOR_MPS')
    assert Event4Base(ROOT, throttle_floor=True, safety_reflex=False).floor_mps == pytest.approx(.3024, abs=1e-3)
