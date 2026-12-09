"""LaneFilter: 2-state lane Kalman filter (no ROS). Run: PYTHONPATH=../robot_description python -m pytest -q test/test_lane_filter.py"""

import math

import pytest

from robot_navigation.lane_filter import LaneFilter, to_lane_frame

FRONT_X, REAR_X = .17, -.11


def test_mapping_front_rear():
    assert to_lane_frame('front', .2, .1) == (.2, .1)
    assert to_lane_frame('rear', .2, .1) == (-.2, .1)


def test_predict_moves_y_with_heading():
    f = LaneFilter()
    f.start(0., y0=0.)
    f.predict(1., .1, 1.)
    assert f.y == pytest.approx(math.sin(.1))
    f.predict(-1., .1, 1.)
    assert f.y == pytest.approx(0., abs=1e-9)


def test_variance_grows_while_coasting():
    f = LaneFilter()
    f.start(0., y0=0.)
    f.predict(1., 0., 1.)
    one_metre = f.sigma_y
    for _ in range(9):
        f.predict(1., 0., 1.)
    assert f.sigma_y > one_metre


def test_first_frame_pulls_estimate():
    f = LaneFilter()
    f.start(0.)
    assert f.update('front', .3, 0., .9, FRONT_X, 0., 0.) == 'accepted'
    assert abs(f.y - .3) < .05


def test_camera_offset_corrected_to_base_link():
    f = LaneFilter()
    f.start(0., y0=0.)
    psi = .1                        # car centred, pointing 0.1 rad left: the front lens sits 0.017 m left
    f.update('front', FRONT_X * math.sin(psi), psi, .9, FRONT_X, psi, 0.)
    assert f.y == pytest.approx(0., abs=.01)


def converge(f, n=10, y=0., t0=0.):
    for i in range(n):
        f.update('front', y, 0., .7, FRONT_X, 0., t0 + i * .05)


def test_jump_rejected():
    f = LaneFilter()
    f.start(0.)
    converge(f)
    assert f.update('front', .7, 0., .7, FRONT_X, 0., 1.) == 'rejected'
    assert abs(f.y) < .05


def test_reacquire_needs_both_cameras_agreeing():
    f = LaneFilter()
    f.start(0.)
    converge(f)
    # Five consistent frames, both cameras (rear reports the flipped offset): re-lock on the fifth.
    results = [f.update('front', .5, 0., .7, FRONT_X, 0., 1. + i * .1) if i % 2 == 0
               else f.update('rear', -.5, 0., .7, REAR_X, 0., 1. + i * .1) for i in range(5)]
    assert results == ['rejected'] * 4 + ['reacquired']
    assert f.y == pytest.approx(.5, abs=.02)


def test_one_camera_on_a_wrong_line_cannot_relock():
    f = LaneFilter()
    f.start(0.)
    converge(f)
    results = [f.update('front', .6, 0., .7, FRONT_X, 0., 1. + i * .05) for i in range(10)]
    assert 'reacquired' not in results
    assert abs(f.y) < .05


def test_front_rear_disagree():
    f = LaneFilter()
    f.start(0.)
    rear_frames = 0
    for i in range(20):
        if i % 2 == 0:
            f.update('front', .10, 0., .8, FRONT_X, 0., i * .05)
        else:
            f.update('rear', -.60, 0., .8, REAR_X, 0., i * .05)   # rear sees the car 0.60 m left
            rear_frames += 1
    assert abs(f.y - .10) < .05
    assert f.rejected >= rear_frames - 1        # the very first rear frame may pass before front converges


def test_yaw_wraps():
    f = LaneFilter()
    f.start(3.1, y0=0.)
    f.predict(0., -3.1, .04)        # 0.083 rad CCW past +pi
    assert f.psi(-3.1) == pytest.approx(2 * math.pi - 6.2, abs=1e-9)
    assert f.update('front', 0., .08, .8, FRONT_X, -3.1, 0.) == 'accepted'


LANE_W = 1.524


def test_neighbour_lane_frame_corrects_in_our_lane():
    # A camera that sees the next lane reports our offset +- one lane width: unwrapped, it is a good measurement.
    f = LaneFilter()
    f.start(0.)
    converge(f, y=.05)
    assert f.update('front', .05 - LANE_W, 0., .7, FRONT_X, 0., 1.) == 'accepted'
    assert f.update('rear', -(.05 + LANE_W), 0., .7, REAR_X, 0., 1.05) == 'accepted'
    assert f.y == pytest.approx(.05, abs=.02)
    assert f.unwrapped == 2


def test_relock_on_a_line_cannot_jump_a_lane():
    # Native sim 2026-12-08: car on the right line (y -0.72), both cameras centred on the NEXT lane (they read
    # +0.70 for the car): before the unwrap the filter re-locked to +0.69. Now those frames are the car at -0.82.
    f = LaneFilter()
    f.start(0.)
    converge(f, y=-.70)
    results = [f.update('front', .70, 0., .7, FRONT_X, 0., 1. + i * .1) if i % 2 == 0
               else f.update('rear', -.70, 0., .7, REAR_X, 0., 1. + i * .1) for i in range(6)]
    assert 'reacquired' not in results
    assert f.y < -.6


def test_no_unwrap_while_uncertain():
    # After a long blind stretch sigma_y is large and the nearest-lane guess is unreliable: frames go to the
    # normal gate unchanged.
    f = LaneFilter()
    f.start(0.)
    for _ in range(200):
        f.predict(1.5, 0., .1)
    assert f.sigma_y > LANE_W / 4
    f.update('front', 1.0, 0., .9, FRONT_X, 0., 30.)
    assert f.unwrapped == 0
    assert f.y > .5
