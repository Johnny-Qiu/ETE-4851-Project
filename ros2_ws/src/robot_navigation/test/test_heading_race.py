"""Real-car race policy tests without ROS or hardware."""

import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from robot_description.camera_geometry import load_cameras
from robot_navigation.heading_race import HeadingRace

ROOT = Path(__file__).resolve().parents[4]
CONFIG = ROOT / 'johnny/config'


def make_race(**options):
    geometry = json.loads((CONFIG / 'robot_geometry.json').read_text())
    cameras = load_cameras(CONFIG / 'camera_geometry.json',
                           ROOT / 'simulation/coppeliasim/config/camera_mounts.json')
    return HeadingRace(geometry, cameras, 28.96, speed_fraction=.5, target_overshoot_m=.4,
                       **options)


def feedback(race, now, speed=0.):
    race.wheel_input(now, speed, 0., now)
    race.imu_input(now, now)


def advance(race, begin, end, speed=0.):
    for step in range(begin, end + 1):
        now = step / 25
        feedback(race, now, speed)
        result = race.tick(now, now)
    return result


def lane(stamp, camera='front', **changes):
    values = dict(camera=camera, stamp=stamp, confidence=.5, lane_width_m=1.39,
                  lateral_offset_m=.18, heading_err_rad=0., tape_distance_m=None)
    values.update(changes)
    return values


@pytest.mark.parametrize('camera,direction', [('front', 1), ('rear', -1)])
def test_camera_loss_keeps_heading_hold_speed(camera, direction):
    race = make_race()
    feedback(race, 0.)
    assert race.start(0., 0.)[0]  # Blind start with valid wheel and heading feedback.
    if direction < 0:
        race.state, race.s = 'RETURN', 20.
    feedback(race, .04, .7 * direction)
    assert race.lane_input(lane(.04, camera), .04, .04)
    cmd = race.tick(.04, .04)
    assert cmd.mode == '4ws' and cmd.vx == pytest.approx(.835 * direction)
    assert cmd.wz < 0.
    feedback(race, .08, .7 * direction)
    assert not race.lane_input(lane(.08, camera, confidence=.49), .08, .08)
    assert not race.lane_input(lane(.06, camera), .08, .08)  # Older good frame cannot revive trim.
    cmd = race.tick(.08, .08)
    assert cmd.vx == pytest.approx(.835 * direction)
    assert cmd.wz == 0. and cmd.reason == 'heading hold'
    assert race.lane_input(lane(.12, camera), .12, .12)
    assert advance(race, 3, 3, .7 * direction).wz < 0.
    cmd = advance(race, 4, 9, .7 * direction)
    assert cmd.vx == pytest.approx(.835 * direction)
    assert cmd.wz == 0.


def test_wheel_or_imu_loss_stops_and_latches_fault():
    race = make_race()
    race.wheel_input(0., 0., 0., 0.)
    assert not race.start(0., 0.)[0]
    race.imu_input(0., 0.)
    assert race.start(0., 0.)[0]
    for step in range(1, 8):
        now = step / 25
        race.wheel_input(now, .7, 0., now)
    assert race.tick(now, now).vx == 0.
    assert race.state == 'FAULT'
    feedback(race, .32, 0.)
    assert race.tick(.32, .32).vx == 0.


def test_rear_jump_falls_back_and_recovers_at_the_same_speed():
    race = make_race(filter_rear_lane_jumps=True)
    feedback(race, 0.)
    assert race.start(0., 0.)[0]
    race.state, race.s = 'RETURN', 20.

    def receive(step, offset, confidence=.7):
        now = step / 25
        feedback(race, now, -.98)
        accepted = race.lane_input(lane(now, 'rear', lateral_offset_m=offset, confidence=confidence), now, now)
        command = race.tick(now, now)
        assert command.vx == pytest.approx(-.835)
        return accepted, command

    assert receive(1, .08)[0] is False
    accepted, previous = receive(2, .09)
    assert accepted
    accepted, command = receive(3, -.56)
    assert not accepted and command.wz == previous.wz
    assert receive(4, .10)[0] is True
    assert receive(5, -.48)[0] is False
    accepted, command = receive(6, -.47, confidence=.2)
    assert not accepted and command.wz == 0. and command.reason == 'heading hold'
    assert receive(7, -.46)[0] is False
    accepted, command = receive(8, -.44)
    assert accepted and command.wz > 0.

    assert advance(race, 9, 15, -.98).wz == 0.
    assert receive(16, -.41)[0] is False
    assert receive(17, -.40)[0] is True


@pytest.mark.parametrize('use_tape', [False, True])
def test_repeat_tape_with_one_metre_odom_error_and_latched_release(use_tape):
    race = make_race(use_confirmed_tape=use_tape)
    feedback(race, 0.)
    assert race.start(0., 0.)[0]
    race.s = 27.
    shifted_plane = race.nominal_plane('front') - 1.1

    def report(step, offset):
        now = step / 25
        feedback(race, now, .7)
        distance = shifted_plane + offset - race.s - race.cameras['front']['xyz'][0]
        race.lane_input(lane(now, tape_distance_m=distance - race.tape_bias - race.tape_width), now, now)

    report(1, 0.)
    report(2, .40)
    report(3, 0.)
    report(4, 0.)
    assert not race.planes
    report(5, 0.)
    assert race.planes['front'] == pytest.approx(shifted_plane)
    race.s = shifted_plane + .31 - race.cameras['front']['tire_edge_x_m']
    cmd = race.tick(.20, .20)
    assert cmd.state == ('TURN' if use_tape else 'UPHILL')
    if use_tape:
        assert cmd.vx == 0.
        report(6, .40)
        assert race.endpoint == pytest.approx(shifted_plane)


def test_uphill_creep_then_stop_before_reverse_without_camera():
    race = make_race()
    feedback(race, 0.)
    assert race.start(0., 0.)[0]
    nominal = race.nominal_plane('front')
    tire = race.cameras['front']['tire_edge_x_m']
    race.s = nominal + .32 - tire
    assert advance(race, 1, 1, 1.).state == 'TURN'
    race.s = nominal - .03 - tire  # Coast/rollback leaves the tire short.
    cmd = advance(race, 2, 10)
    assert cmd.state == 'TURN' and cmd.vx == pytest.approx(.50)
    race.s = nominal + .41 - tire
    assert advance(race, 11, 11, .15).vx == 0.
    cmd = advance(race, 12, 20)
    assert cmd.state == 'RETURN' and cmd.vx == 0.
    cmd = advance(race, 21, 21)
    assert cmd.vx == pytest.approx(-.835) and cmd.wz == 0.


def test_downhill_releases_before_crossing_and_waits_for_rest():
    race = make_race()
    feedback(race, 0.)
    assert race.start(0., 0.)[0]
    race.state = 'RETURN'
    race.s = race.nominal_plane('rear') - race.cameras['rear']['tire_edge_x_m'] + .20
    cmd = advance(race, 1, 1, -1.76)
    assert cmd.state == 'FINISH' and cmd.vx == 0. and cmd.wz == 0.
    assert race.finish_s is None
    race.s -= .35
    assert advance(race, 2, 2, -.20).state == 'FINISH'
    assert race.finish_s == .08
    assert advance(race, 3, 11).state == 'DONE'


@pytest.mark.parametrize('confirmed', [False, True])
def test_finish_extension_uses_creep_for_wheel_only_and_respects_confirmed_tape(confirmed):
    race = make_race(use_confirmed_tape=confirmed, finish_odom_extension_m=.10)
    feedback(race, 0.)
    assert race.start(0., 0.)[0]
    race.state = 'RETURN'
    plane = race.nominal_plane('rear')
    tire = race.cameras['rear']['tire_edge_x_m']
    if confirmed:
        race.planes['rear'] = plane
    race.s = plane + .0 - tire   # release point for the measured 0.25 m downhill coast (2026-12-10; was +.22 for 0.47 m)
    assert advance(race, 1, 1, -1.76).state == 'FINISH'
    assert race.endpoint == pytest.approx(plane if confirmed else plane - .10)

    race.s = plane - .05 - tire  # Past the old wheel finish, short of the calibrated one.
    stopped = advance(race, 2, 11)
    if confirmed:
        assert stopped.state == 'DONE' and stopped.vx == 0.
        return

    assert stopped.state == 'FINISH' and stopped.vx == -.50
    assert race.finish_s is None
    race.s = plane - .21 - tire
    assert advance(race, 12, 12, -.15).vx == 0.
    assert advance(race, 13, 22).state == 'DONE'


def test_creep_with_no_wheel_progress_faults():
    race = make_race()
    feedback(race, 0.)
    assert race.start(0., 0.)[0]
    race.state = 'TURN'
    race.endpoint = race.nominal_plane('front')
    race.s = race.endpoint - race.cameras['front']['tire_edge_x_m'] - .1
    assert advance(race, 1, 10).vx == .50
    cmd = advance(race, 11, 80)
    assert cmd.state == 'FAULT' and cmd.vx == 0.


def test_real_base_blends_trim_then_retains_its_imu_reference():
    pytest.importorskip('rclpy')
    pytest.importorskip('robot_hardware')
    from robot_hardware.base_node import BaseNode
    from robot_hardware.drive_model import DriveModel
    from robot_hardware.heading_hold import HeadingHold

    model = DriveModel(json.loads((CONFIG / 'robot_geometry.json').read_text()),
                       json.loads((CONFIG / 'drive_setup.json').read_text()))
    output = {}
    control = SimpleNamespace(drive=lambda value: output.update(throttle=value),
                              steer=lambda value: output.update(steering=value))
    hold = HeadingHold()
    base = SimpleNamespace(cmd=(.835, 0., 0.), cmd_time=1., safety=None, model=model, hold=hold,
                           hold_blend=True, delta=0., yaw=.1, throttle=0., control=control,
                           # crab state (base_node since J40b), neutral: a race never crabs
                           crab_t0=None, crab_yaw=None, crab_int=0., crab_rear_scale=1., crab_rear_scale_left=0.,
                           crab_rear_lag_s=0., crab_rear_lag_left_s=0., crab_ramp_s=0., crab_exit_lag_s=0.,
                           crab_exit_lag_left_s=0., crab_exit_ramp_s=0., crab_left=False, crab_last=None,
                           crab_exit_t0=None, beta=0., safety_stop=False, reason='Armed')
    BaseNode.drive(base, 1., .04)
    assert hold.target == .1
    base.cmd, base.yaw = (.835, 0., -.20), .12
    BaseNode.drive(base, 1.04, .04)
    blended_delta = base.delta
    assert hold.target == .1
    assert blended_delta < model.delta_for(.835, -.20)
    base.cmd = (.835, 0., 0.)
    BaseNode.drive(base, 1.08, .04)
    assert hold.target == .1 and blended_delta < base.delta < 0.
    assert output['throttle'] > 0.
    base.hold_blend = False
    base.cmd = (.835, 0., -.20)
    BaseNode.drive(base, 1.12, .04)
    assert hold.target is None  # Legacy turns release heading hold.
