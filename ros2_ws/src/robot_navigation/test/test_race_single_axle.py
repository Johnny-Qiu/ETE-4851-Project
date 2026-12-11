"""2026-12-11 race options: single-axle steering (front uphill, rear return) and ignoring the rear camera uphill."""
from robot_navigation.heading_race import HeadingRace
from robot_navigation.lane_race import LaneRace, drive_ready


def _race(cls):
    race = cls.__new__(cls)
    race.state = 'IDLE'
    return race


def test_default_is_4ws_on_every_leg():
    race = _race(HeadingRace)
    for state in ('IDLE', 'LAUNCH', 'UPHILL', 'TURN', 'RETURN', 'FINISH'):
        race.state = state
        assert race.mode == '4ws'


def test_single_axle_front_uphill_rear_return():
    race = _race(HeadingRace)
    race.single_axle = True
    for state, mode in (('LAUNCH', 'front'), ('UPHILL', 'front'), ('TURN', 'front'), ('RETURN', 'rear'), ('FINISH', 'rear')):
        race.state = state
        assert race.mode == mode


def test_drive_ready_accepts_single_axle_modes_only_when_asked():
    status = dict(state='armed', fw='9', steer_mode='front', heading_hold=False, heading_hold_blend=False)
    assert not drive_ready(status, True)
    assert drive_ready(status, True, ('4ws', 'front', 'rear'))


def test_rear_camera_ignored_uphill_when_off():
    assert LaneRace.lane_rear_uphill is True
