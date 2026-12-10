from pathlib import Path
from types import SimpleNamespace

import pytest

from event4_base import Event4Base


ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize('v', [.05, .08, -.08, -.215])
def test_grass_floor_preserves_the_signed_turn_radius(v):
    model = Event4Base(ROOT, throttle_floor=True, safety_reflex=False)
    speed, yaw, limited, stopped = model.apply(0, v, .2)
    assert abs(speed) == pytest.approx(.216)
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
    assert model.apply(.01, .08, 0.) == pytest.approx((.216, 0., False, False))
    assert model.apply(.01, .8, 0.) == (0., 0., True, True)
    assert model.apply(.4, .08, 0.) == (0., 0., True, True)
    assert model.apply(.4, -.8, 0.) == (-.4, 0., True, False)


def test_reflex_can_run_without_throttle_floor():
    model = Event4Base(ROOT, throttle_floor=False, safety_reflex=True)
    scan = SimpleNamespace(header=SimpleNamespace(frame_id='laser'), ranges=[.09],
                           angle_min=0., angle_increment=.01, range_min=.04)
    model.update_scan(0, scan)
    assert model.apply(.01, .08, 0.) == (.08, 0., False, False)
