"""Closed-loop Event 2 lane-keeping sim: kinematic 4WS car + LaneFilter + lane_steer (no ROS).

Run: PYTHONPATH=../robot_description python -m pytest -q test/test_lane_steer_sim.py
The car is simulated in the lane frame (lane direction 0). Steering reaches the wheels after `lag_s`; a constant
steering bias (the car pulls left; 0.5 deg measured from the 2026-12-08 lane runs) and a sideways crab that wheels/IMU cannot see act on the TRUE pose only. Both
cameras report the true pose with noise, dropouts and occasional jumps; the controller sees only the filter.
"""

import math
import random

import pytest

from robot_navigation.lane_filter import LaneFilter, LaneSteer, lane_steer

WHEELBASE = .225
X_CAM = {'front': .17, 'rear': -.11}
CAP = 2 * math.tan(math.radians(6.)) / WHEELBASE   # |wz| / |v| at the 6 deg cap


def run_leg(v, seconds, lag_s=.3, bias_deg=.5, crab_mps=.01, cam_hz=15., dropout=.1, jump_p=.05, seed=0, jump_m=.6,
            y0=0., yaw_drift_rad_s=math.radians(.5) / 60, psis=None):
    rng = random.Random(seed)
    dt = .04
    y, psi = y0, 0.
    lane = LaneFilter()
    lane.start(0., y0=0.)          # staged at the lane centre by hand (race procedure)
    steer = LaneSteer()
    queue = [0.] * int(round(lag_s / dt))
    k_bias = 2 * math.tan(math.radians(bias_deg)) / WHEELBASE
    next_frame = {'front': 0., 'rear': .5 / cam_hz}
    out = []
    for i in range(int(seconds / dt)):
        t = i * dt
        yaw = psi + yaw_drift_rad_s * t             # IMU heading (lane direction is 0)
        for cam in ('front', 'rear'):
            if t >= next_frame[cam]:
                next_frame[cam] += 1. / cam_hz
                if rng.random() < dropout:
                    continue
                lens = y + X_CAM[cam] * math.sin(psi) + rng.gauss(0., .03)
                if rng.random() < jump_p:
                    lens += rng.choice((-jump_m, jump_m))
                offset = lens if cam == 'front' else -lens
                lane.update(cam, offset, psi + rng.gauss(0., math.radians(1.)), .7, X_CAM[cam], yaw, t)
        wz = steer.step(lane.y, lane.psi(yaw), v, WHEELBASE, dt)
        queue.append(wz / v)
        k = queue.pop(0) + k_bias
        psi += v * k * dt
        y += (v * math.sin(psi) + crab_mps) * dt
        lane.predict(v, psi + yaw_drift_rad_s * (t + dt), dt)
        out.append(y)
        if psis is not None:
            psis.append(psi)
    return out, lane


def settled(ys, skip_s=2.):
    return ys[int(skip_s / .04):]


def test_uphill_day_stays_centred():
    ys, _ = run_leg(.84, 35.)
    assert max(abs(y) for y in settled(ys)) < .30


def test_downhill_day_stays_centred():
    ys, _ = run_leg(-.94, 32.)
    assert max(abs(y) for y in settled(ys)) < .30


@pytest.mark.parametrize('v,seconds', [(1.53, 20.), (-1.76, 18.)])
def test_full_speed_both_legs(v, seconds):
    ys, _ = run_leg(v, seconds)
    assert max(abs(y) for y in settled(ys)) < .30


@pytest.mark.parametrize('v', [.84, -.94])
def test_night_profile_keeps_racing(v):
    ys, lane = run_leg(v, 32., dropout=.7, jump_p=.2, seed=3)
    assert max(abs(y) for y in ys) < .76            # still inside the 1.524 m lane
    assert lane.rejected > 0


@pytest.mark.parametrize('v', [.84, -.94])
def test_no_oscillation_growth(v):
    ys, _ = run_leg(v, 30., y0=.3, bias_deg=0., crab_mps=0., dropout=0., jump_p=0.)
    first = max(abs(y) for y in ys[:250])
    last = max(abs(y) for y in ys[-250:])
    assert last < first


def test_pull_offset_removed():
    # The car pulls left (measured ~0.5 deg, 2026-12-08) and crabs 1 cm/s: the integral must work the offset out.
    ys, _ = run_leg(.84, 35., dropout=0., jump_p=0.)
    tail = ys[-250:]
    assert sum(abs(y) for y in tail) / len(tail) < .03


def test_steer_reset_clears_integral():
    s = LaneSteer()
    for _ in range(100):
        s.step(.3, 0., .8, WHEELBASE, .04)
    s.reset()
    assert s.step(0., 0., .8, WHEELBASE, .04) == 0.


def test_cap_and_stop():
    assert lane_steer(1., 0., 1., WHEELBASE) == pytest.approx(-CAP)
    # Reversing with the car left of centre: yaw must INCREASE so v*sin(psi) < 0 carries it back right.
    assert lane_steer(1., 0., -1., WHEELBASE) == pytest.approx(CAP)
    assert lane_steer(.3, .1, 0., WHEELBASE) == 0.


@pytest.mark.parametrize('v', [.75, -.9, 1.5, -1.7])
def test_stable_with_long_loop_delay(v):
    # Night 2026-12-08 lane runs weaved +-17 deg (50 %) and +-40 deg (100 %), period ~2.4 s: the real IMU ->
    # wheels delay is longer than the 0.3 s modelled first. Must stay calm at 0.6 s with night-like cameras.
    psis = []
    ys, _ = run_leg(v, 30., lag_s=.6, bias_deg=.5, dropout=.7, jump_p=.2, seed=1, psis=psis)
    tail = psis[100:]
    assert math.degrees(max(tail) - min(tail)) / 2 < 10.
    assert max(abs(y) for y in ys) < .5


@pytest.mark.parametrize('v', [1.5, -1.7])
def test_full_speed_pull_removed(v):
    # Measured pull 2026-12-08: steering +0.03 of travel on both legs (~0.5 deg); 1 deg here for margin.
    ys, _ = run_leg(v, 30., bias_deg=1., dropout=0., jump_p=0.)
    tail = ys[-250:]
    assert abs(sum(tail) / len(tail)) < .05


@pytest.mark.parametrize('v', [.82, -.82, 1.65, -1.65])
def test_neighbour_lane_frames_keep_the_car_centred(v):
    # Native sim 2026-12-08: rendered frames often lock onto the next lane (one lane width off). With 30 % of
    # frames from the neighbouring lane the car must stay in its own lane at the measured 0.45 s loop delay.
    ys, lane = run_leg(v, 34 if abs(v) < 1 else 17, lag_s=.45, jump_p=.3, jump_m=1.524, seed=2)
    assert max(abs(y) for y in settled(ys)) < .35
    assert lane.reacquired == 0
