"""LaneRace: HeadingRace with lane-filter steering (no ROS). Run: PYTHONPATH=../robot_description python -m pytest -q test/test_lane_race.py"""

import json
import math
from pathlib import Path

import pytest

from robot_description.camera_geometry import load_cameras
from robot_navigation.lane_race import LaneRace

ROOT = Path(__file__).resolve().parents[4]
CONFIG = ROOT / 'johnny/config'


def make_race(**options):
    geometry = json.loads((CONFIG / 'robot_geometry.json').read_text())
    cameras = load_cameras(CONFIG / 'camera_geometry.json',
                           ROOT / 'simulation/coppeliasim/config/camera_mounts.json')
    return LaneRace(geometry, cameras, 28.96, speed_fraction=.5, target_overshoot_m=.4, **options)


def feedback(race, now, speed=0., yaw=0.):
    race.wheel_input(now, speed, 0., now)
    race.imu_input(now, now, yaw)


def lane(stamp, camera='front', **changes):
    values = dict(camera=camera, stamp=stamp, confidence=.8, lane_width_m=1.45,
                  lateral_offset_m=0., heading_err_rad=0., tape_distance_m=None)
    values.update(changes)
    return values


def started(race):
    feedback(race, 0.)
    ok, why = race.start(0., 0.)
    assert ok, why
    return race


def cap(race, vx):
    return abs(vx) * 2 * math.tan(math.radians(6.)) / race.wheelbase


def test_start_requires_yaw():
    race = make_race()
    race.wheel_input(0., 0., 0., 0.)
    race.imu_input(0., 0.)
    ok, why = race.start(0., 0.)
    assert not ok and 'yaw' in why


def test_uses_rear_camera_uphill():
    race = started(make_race())
    for step in range(1, 11):
        now = step / 25
        feedback(race, now, .7)
        race.lane_input(lane(now, 'rear', lateral_offset_m=-.2), now, now)   # rear: car 0.2 m LEFT
        cmd = race.tick(now, now)
    assert race.state == 'UPHILL' and cmd.vx > 0
    assert cmd.wz < 0.                                                       # steer right, back to centre
    assert race.lane_status()['lane_y'] > .1


def test_coasting_keeps_speed_and_reason():
    race = started(make_race())
    for step in range(1, 76):
        now = step / 25
        feedback(race, now, .7)
        cmd = race.tick(now, now)
    assert cmd.vx == pytest.approx(.835)
    assert cmd.reason == 'lane centre (coasting)'


def test_reason_with_fresh_frames():
    race = started(make_race())
    feedback(race, .04, .7)
    race.lane_input(lane(.04, lateral_offset_m=.05), .04, .04)
    assert race.tick(.04, .04).reason == 'lane centre'


def test_old_frame_uses_nearest_yaw():
    race = started(make_race())
    for step in range(1, 26):
        now = step / 25
        feedback(race, now, 0., 0. if now <= .8 else .2)      # car yawed 0.2 rad after 0.8 s
    assert not race.lane_input(lane(-2.), 1., 1.)               # 3 s old: refused, no exception
    b_before = race.filter.b
    assert race.lane_input(lane(.8), .9, .9)                    # 0.1 s old, taken when yaw was still 0
    assert race.filter.b == pytest.approx(b_before, abs=.005)


def test_turnaround_no_spike():
    race = started(make_race())
    vx = 0.
    states = set()
    for step in range(1, 25 * 120):
        now = step / 25
        feedback(race, now, vx)
        for camera in ('front', 'rear'):
            race.lane_input(lane(now, camera, lateral_offset_m=.1 if camera == 'front' else -.1), now, now)
        cmd = race.tick(now, now)
        states.add(race.state)
        assert abs(cmd.wz) <= cap(race, cmd.vx) + 1e-9
        target = cmd.vx
        vx += max(-1.5 / 25, min(1.5 / 25, target - vx))      # crude plant: 1.5 m/s^2
        if race.state in ('DONE', 'FAULT'):
            break
    assert 'RETURN' in states
    assert race.state == 'DONE', race.last_reason


def test_status_fields():
    race = started(make_race())
    assert set(race.lane_status()) == {'lane_y', 'lane_psi', 'lane_sigma_y', 'lane_accepted', 'lane_rejected',
                                       'lane_reacquired'}


def test_reset_clears_filter():
    race = started(make_race())
    feedback(race, .04, .7)
    race.lane_input(lane(.04, lateral_offset_m=.3), .04, .04)
    race.reset()
    assert race.lane_status()['lane_accepted'] == 0 and not race.filter.started


def test_drive_ready_rule():
    from robot_navigation.lane_race import drive_ready
    base = dict(state='armed', fw='9', steer_mode='4ws')
    held = dict(base, heading_hold=True, heading_hold_blend=True)
    free = dict(base, heading_hold=False, heading_hold_blend=False)
    assert drive_ready(held, lane_filter=False) and not drive_ready(held, lane_filter=True)
    assert drive_ready(free, lane_filter=True) and not drive_ready(free, lane_filter=False)
    assert not drive_ready(dict(free, heading_hold=True), lane_filter=True)     # unblended hold also fights
    assert not drive_ready(dict(free, state='disarmed'), lane_filter=True)
    assert not drive_ready({}, lane_filter=True)


@pytest.mark.parametrize('both_fresh', [True, False])
def test_start_ignores_disagreeing_or_lone_camera(both_fresh):
    # Car staged at the centre; the rear camera sits on a seam and reads the car 0.6 m left (rear offset -0.6).
    race = make_race()
    feedback(race, 0.)
    if both_fresh:
        race.lane_input(lane(0., 'front', lateral_offset_m=0.), 0., 0.)
    race.lane_input(lane(0., 'rear', lateral_offset_m=-.6), 0., 0.)
    assert race.start(0., 0.)[0]
    for step in range(1, 200):
        now = step / 25
        feedback(race, now, .7)
        race.lane_input(lane(now, 'rear', lateral_offset_m=-.6), now, now)    # seam camera first every time
        race.lane_input(lane(now, 'front', lateral_offset_m=0.), now, now)
        race.tick(now, now)
    assert abs(race.filter.y) < .1


def test_start_uses_agreeing_cameras():
    race = make_race()
    feedback(race, 0.)
    race.lane_input(lane(0., 'front', lateral_offset_m=.2), 0., 0.)
    race.lane_input(lane(0., 'rear', lateral_offset_m=-.2), 0., 0.)          # both: car 0.2 m left
    assert race.start(0., 0.)[0]
    assert race.filter.y == pytest.approx(.2, abs=.01)
