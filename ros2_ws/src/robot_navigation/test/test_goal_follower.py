"""Closed-loop checks of the real-car goal follower (pure logic, no ROS).

Plant: bicycle-like car, curvature follows the command through a 0.5 s delay plus 0.15 s lag (Event 2 measured
0.4-0.6 s IMU -> wheels), speed through a 0.3 s lag, curvature capped at 1/0.40 m (lock).
"""
import math

import pytest

from robot_navigation.goal_follower import (Follower, FollowerConfig, StallBoost, dubins_paths, field_obstacles,
                                            point_in_box, sample_path, wrap)

DT = 0.05


def drive(follower, pose, goal, seconds=40., delay_s=0.5, stall_until=0., boost=None):
    follower.set_goal(goal)
    x, y, yaw = pose
    v = k = 0.
    queue = [0.] * int(delay_s / DT)
    trace = []
    state = 'DRIVING'
    for n in range(int(seconds / DT)):
        t = n * DT
        vc, kc, state = follower.command((x, y, yaw), v, None, t)
        if boost is not None and state == 'DRIVING':
            vc = boost.update(t, x, y, vc)
        if state != 'DRIVING' and state != 'REVERSING':
            break
        queue.append(kc)
        k += (max(-2.5, min(2.5, queue.pop(0))) - k) * DT / 0.15
        v += (vc - v) * DT / 0.3
        if t < stall_until and vc < 0.6:   # grass: low command does not move the car
            v = 0.
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw = wrap(yaw + v * k * DT)
        trace.append((x, y, yaw))
    return state, (x, y, yaw), trace


def test_dubins_paths_reach_goal():
    for goal in ((3., 0., 0.), (0., 3., math.pi), (-2., -1., 1.)):
        words = list(dubins_paths((0., 0., 0.), goal, 0.7))
        assert words
        end = sample_path((0., 0., 0.), min(words)[1], 0.7)[-1]
        assert math.hypot(end[0] - goal[0], end[1] - goal[1]) < 0.03


def test_j9_straight_3m():
    state, (x, y, _), _ = drive(Follower(), (0., 0., 0.), (3., 0., 0.))
    assert state == 'SUCCEEDED'
    assert math.hypot(x - 3., y) < 0.3


def test_goal_behind_turns_around_without_reverse_and_arrives():
    state, (x, y, _), trace = drive(Follower(), (0., 0., 0.), (-3., 1., math.pi))
    assert state == 'SUCCEEDED' and math.hypot(x + 3., y - 1.) < 0.3


@pytest.mark.parametrize('delay', [0.3, 0.6])
def test_no_weave_on_a_long_straight(delay):
    _, _, trace = drive(Follower(FollowerConfig(max_speed=1.2)), (0., 0., 0.), (8., 0., 0.), delay_s=delay)
    # after settling, the car stays within 0.15 m of the line
    assert max(abs(p[1]) for p in trace[60:]) < 0.15


def test_plans_around_a_cinder_block():
    block = (3., 0., math.pi / 2, .4064, .2032)    # long face across the line
    f = Follower(obstacles=[block])
    state, _, trace = drive(f, (0., 0., 0.), (6., 0., 0.))
    assert state == 'SUCCEEDED'
    assert not any(point_in_box(p, block, 0.15) for p in trace)


def test_hide_next_to_a_block_is_reachable():
    block = (6.096, .6096, math.pi / 2, .4064, .2032)
    hide = (6.096 + .1 + .25 + .3, .6096, math.pi)   # parked 0.25 m behind the block, facing the origin
    state, (x, y, _), trace = drive(Follower(obstacles=[block]), (0., 0., 0.), hide, seconds=60)
    assert state == 'SUCCEEDED' and math.hypot(x - hide[0], y - hide[1]) < 0.3
    assert not any(point_in_box(p, block, 0.1) for p in trace)


def test_preempt_restarts_toward_the_new_goal():
    f = Follower()
    drive(f, (0., 0., 0.), (5., 0., 0.), seconds=2.)
    state, (x, y, _), _ = drive(f, (1., 0., 0.), (1., 3., math.pi / 2))
    assert state == 'SUCCEEDED' and math.hypot(x - 1., y - 3.) < 0.3


def test_stall_boost_gets_a_stalled_car_moving():
    f = Follower(FollowerConfig(max_speed=0.4))
    state, (x, y, _), _ = drive(f, (0., 0., 0.), (3., 0., 0.), stall_until=8., boost=StallBoost())
    assert state == 'SUCCEEDED'


def test_aborts_when_stuck():
    f = Follower(FollowerConfig(progress_s=3., blocked_backup_s=0.))
    f.set_goal((5., 0., 0.))
    for n in range(100):
        v, k, state = f.command((0., 0., 0.), 0., None, n * DT)
    assert state.startswith('ABORTED') and (v, k) == (0., 0.)


def test_speed_limit_respected():
    f = Follower(FollowerConfig(max_speed=1.5))
    f.set_goal((10., 0., 0.))
    v, _, _ = f.command((0., 0., 0.), 0., 0.5, 0.)
    assert v <= 0.5 + 1e-9


def test_field_obstacles_from_config_files():
    import json
    from pathlib import Path
    cfg = Path(__file__).resolve().parents[1] / 'config'
    boxes = field_obstacles(json.loads((cfg / 'event_posts.json').read_text()),
                            json.loads((cfg / 'event_blocks.json').read_text()), 'ccw')
    assert len(boxes) == 8
    assert any(abs(b[0] - 6.096) < 1e-6 and abs(b[1] - .6096) < 1e-6 for b in boxes)


def _pull_run(vmax, delay, pull=0.15, start=(0., .6, math.radians(25)), goal=(12., 0., 0.)):
    """Car pulls left by `pull` 1/m of curvature (J10: ~0.2 steering held right all run)."""
    f = Follower(FollowerConfig(max_speed=vmax))
    f.set_goal(goal)
    x, y, yaw = start
    v = k = 0.
    q = [0.] * int(delay / DT)
    ys = []
    state = 'DRIVING'
    for n in range(int(40 / DT)):
        vc, kc, state = f.command((x, y, yaw), v, None, n * DT)
        if state != 'DRIVING':
            break
        q.append(kc)
        k += (max(-2.5, min(2.5, q.pop(0) + pull)) - k) * DT / .15
        v += (vc - v) * DT / .3
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw = wrap(yaw + v * k * DT)
        ys.append((x, y))
    return state, (x, y), ys


@pytest.mark.parametrize('delay', [0.4, 0.6])
def test_steering_pull_is_trimmed_out(delay):
    state, _, ys = _pull_run(0.8, delay, start=(0., 0., 0.))
    assert state == 'SUCCEEDED'
    assert max(abs(y) for x, y in ys if 4 < x < 10) < 0.15


@pytest.mark.parametrize('vmax', [0.8, 1.2, 1.5])
def test_arrives_off_line_without_looping_round_the_goal(vmax):
    # 2026-12-08: arriving 0.35 m beside the goal at 1.5 m/s used to replan a full circle
    state, (x, y), ys = _pull_run(vmax, 0.6)
    assert state == 'SUCCEEDED' and math.hypot(x - 12., y) < 0.5
    assert max(x for x, _ in ys) < 12.8


def test_resent_reached_goal_backs_up_and_gets_closer():
    # 2026-12-08 CoppeliaSim seed 2: goal re-sent every second after SUCCEEDED, car never moved again
    f = Follower()
    state, (x, y, yaw), _ = drive(f, (0., 0., 0.), (3., 0.5, 0.3))
    assert state == 'SUCCEEDED'
    f.set_goal((3., 0.5, 0.3))
    v, _, st = f.command((3. - 0.2, 0.5, 0.3), 0., None, 100.)   # 0.2 m short: outside the tight 0.12 m
    assert st == 'REVERSING' and v < 0


def test_resent_goal_already_on_it_succeeds_without_backing_up():
    # C2 planner_1208d: the Evader re-sent its reached hide every ~4 s; backing up each time kept the car moving
    f = Follower()
    f.done_goal = (3., 0.5, 0.3)
    f.set_goal((3., 0.5, 0.3))
    v, w, st = f.command((3.05, 0.48, 0.35), 0., None, 100.)
    assert st == 'SUCCEEDED' and v == 0 and w == 0


# ---------------------------------------------------------------- curve speed cap (J31 prep, 2026-12-08)
def test_curve_speed_cap_formula():
    from robot_navigation.goal_follower import curve_speed_cap
    R = 0.7
    straight = sample_path((0., 0., 0.), [('S', 3.)], R)
    assert curve_speed_cap(straight, 0, 0., 2.0, 0.6, 3.) == math.inf
    assert curve_speed_cap(straight, 0, 1 / R, 2.0, 0.6, 3.) == pytest.approx(math.sqrt(2.0 * R))   # commanded
    arc_now = sample_path((0., 0., 0.), [('L', 2.)], R)
    assert curve_speed_cap(arc_now, 0, 0., 2.0, 0.6, 3.) == pytest.approx(math.sqrt(2.0 * R), rel=1e-3)
    arc_1m = sample_path((0., 0., 0.), [('S', 1.), ('R', 2.)], R)   # may still be faster by what it brakes in 1 m
    assert curve_speed_cap(arc_1m, 0, 0., 2.0, 0.6, 3.) == pytest.approx(math.sqrt(2.0 * R + 2 * 0.6 * 1.), rel=1e-3)
    assert curve_speed_cap(arc_1m, 0, 0., 2.0, 0.6, 0.5) == math.inf    # beyond the horizon
    assert curve_speed_cap(arc_now, 0, 2., 0., 0.6, 3.) == math.inf      # 0 = off


def lateral_run(lat, goal, v0=0., max_speed=1.5):
    """Closed loop as drive(), starting at speed v0; returns (state, end pose, peak plant lateral accel v^2 |k|)."""
    f = Follower(FollowerConfig(max_speed=max_speed, max_lat_accel=lat))
    f.set_goal(goal)
    x = y = yaw = k = 0.
    v = v0
    queue = [0.] * int(0.5 / DT)
    peak, state = 0., 'DRIVING'
    for n in range(int(40 / DT)):
        vc, kc, state = f.command((x, y, yaw), v, None, n * DT)
        if state not in ('DRIVING', 'REVERSING'):
            break
        queue.append(kc)
        k += (max(-2.5, min(2.5, queue.pop(0))) - k) * DT / 0.15
        v += (vc - v) * DT / 0.3
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw = wrap(yaw + v * k * DT)
        peak = max(peak, v * v * abs(k))
    return state, (x, y, yaw), peak


@pytest.mark.parametrize('goal, v0', [((2., 6., math.pi / 2), 1.5), ((3., -6., -math.pi / 2), 0.),
                                      ((-2., 5., math.pi), 1.5)])
def test_curve_cap_limits_lateral_accel_at_1p5(goal, v0):
    s_on, (x, y, _), on = lateral_run(2.0, goal, v0)
    s_off, _, off = lateral_run(0., goal, v0)
    assert s_on == 'SUCCEEDED' and math.hypot(x - goal[0], y - goal[1]) < 0.3
    assert off > 3.0          # uncapped: a 0.7 m plan arc at 1.5 m/s, plus delay overshoot, is well over grass grip
    assert on < 2.0           # capped, with the 0.65 s steering delay of the plant


def test_curve_cap_leaves_straight_line_speed():
    state, (x, y, _), peak = lateral_run(2.0, (6., 0., 0.))
    assert state == 'SUCCEEDED' and math.hypot(x - 6., y) < 0.3
    assert peak < 0.5


def test_resend_after_abort_is_not_tight():
    """A goal re-sent after a no-progress ABORT drives on; only a re-sent SUCCEEDED goal backs up (tight)."""
    f = Follower(FollowerConfig())
    goal = (2., 0., 0.)
    f.set_goal(goal)
    f.done_goal, f.state = goal, 'ABORTED: no progress for 10 s'
    f.set_goal(goal)
    assert not f.tight and f.state == 'DRIVING'
    f.done_goal, f.state = goal, 'SUCCEEDED'
    f.set_goal(goal)
    assert f.tight and f.state == 'REVERSING'


def test_yaw_backup_steers_toward_goal_axis():
    """Backing up for a yaw goal, left of the goal axis (y > 0) facing it: the back-up curves back toward y = 0."""
    f = Follower(FollowerConfig())
    goal = (0., 0., 0.)
    f.set_goal(goal)
    f.done_goal, f.state = goal, 'SUCCEEDED'
    f.set_goal(goal)
    x, y, yaw = -0.1, 0.3, -0.3
    for n in range(int(2.0 / DT)):
        v, k, state = f.command((x, y, yaw), -0.35 if n else 0., None, n * DT)
        if state != 'REVERSING':
            break
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw = wrap(yaw + v * k * DT)
    assert abs(yaw) < 0.15 and abs(y) < 0.45       # straight back-up: yaw stays -0.3, y grows to ~0.54
    f2 = Follower(FollowerConfig(reverse_axis_m=0.))
    f2.set_goal(goal); f2.done_goal, f2.state = goal, 'SUCCEEDED'; f2.set_goal(goal)
    assert f2.command((-0.1, 0.3, -0.3), -0.35, None, 0.)[1] == 0.


def _blocked(cfg_kw=None):
    f = Follower(FollowerConfig(blocked_backup_s=3., **(cfg_kw or {})))
    f.set_goal((5., 0., 0.))
    return f


def test_blocked_backs_up_and_marks_box():
    """trader2d car_creep_blk seed 65: the LiDAR reflex held the car short of a block for 390 s."""
    f = _blocked()
    t = 0.
    for _ in range(round(2.9 / DT)):
        v, k, state = f.command((0., 0., 0.), 0., None, t, blocked=True)
        t += DT
    assert state == 'DRIVING'
    for _ in range(round(0.25 / DT)):
        v, k, state = f.command((0., 0., 0.), 0., None, t, blocked=True)
        t += DT
        if state != 'DRIVING':
            break
    assert state == 'REVERSING' and v < 0 and k == 0.
    box = f.obstacles[-1]
    assert abs(box[0] - 0.40) < 1e-9 and abs(box[1]) < 1e-9 and f.blocked_count == 1
    x = 0.
    while f.state == 'REVERSING':
        v, k, state = f.command((x, 0., 0.), -0.35, None, t, blocked=False)
        assert k == 0.               # straight back, not toward the goal axis
        x -= 0.35 * DT
        t += DT
    assert -0.6 < x < -0.4
    v, k, state = f.command((x, 0., 0.), 0., None, t, blocked=False)
    assert state == 'DRIVING' and f.path
    assert not any(point_in_box(p, box) for p in f.path)   # replanned around the marked box


def test_not_blocked_when_base_node_says_clear():
    f = _blocked()
    for n in range(200):
        v, k, state = f.command((0., 0., 0.), 0., None, n * DT, blocked=False)
    assert state == 'DRIVING' and f.blocked_count == 0


def test_blocked_timer_survives_goal_resend():
    """Trader reorders every ~5.5 s and event_node re-sends: they must not restart the timer."""
    f = _blocked()
    t, state = 0., ''
    for n in range(int(3.5 / DT)):
        if n % int(1. / DT) == 0:
            f.set_goal((5., 0., 0.) if (n // int(1. / DT)) % 2 else (0., 5., 1.57))
        v, k, state = f.command((0., 0., 0.), 0., None, t, blocked=True)
        t += DT
        if state == 'REVERSING':
            break
    assert state == 'REVERSING'


def test_marked_box_expires():
    f = _blocked(dict(blocked_box_s=5.))
    n0 = len(f.obstacles)
    t = 0.
    while f.state != 'REVERSING':
        f.command((0., 0., 0.), 0., None, t, blocked=True)
        t += DT
    assert len(f.obstacles) == n0 + 1
    f.command((0., 0., 0.), -0.35, None, t + 6., blocked=False)
    assert len(f.obstacles) == n0


def drive_with_reflex(follower, goal, robot=(2.0, 0.0), seconds=60.):
    """A robot (0.4 m) on the straight line that the follower does not know about. A base_node-like reflex stops
    forward motion 0.10 m before it and reports clear_ahead through note_blocked (drive/status safety_stop)."""
    follower.set_goal(goal)
    x = y = yaw = v = 0.
    blocked = None
    min_gap = math.inf
    state = 'DRIVING'
    for n in range(int(seconds / DT)):
        t = n * DT
        follower.note_blocked(t, blocked)
        vc, kc, state = follower.command((x, y, yaw), v, None, t)
        if state not in ('DRIVING', 'REVERSING'):
            break
        ax, ay = robot[0] - x, robot[1] - y
        along, lateral = ax * math.cos(yaw) + ay * math.sin(yaw), abs(-ax * math.sin(yaw) + ay * math.cos(yaw))
        clear = along - 0.2 - 0.17 if along > 0 and lateral < 0.17 + 0.2 else math.inf
        blocked = None
        if vc > 0 and clear <= 0.10:
            vc, blocked = 0., clear
        v = vc
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw = wrap(yaw + v * max(-2.5, min(2.5, kc)) * DT)
        min_gap = min(min_gap, math.hypot(robot[0] - x, robot[1] - y) - 0.2 - 0.17)
    return state, (x, y, yaw), min_gap


def test_blocked_detour_off_by_default_sits_until_no_progress():
    state, _, _ = drive_with_reflex(Follower(), (5., 0., 0.))
    assert state.startswith('ABORTED')


def test_blocked_detour_goes_round_a_parked_robot():
    f = Follower(FollowerConfig(blocked_detour_s=2.0))
    state, (x, y, _), min_gap = drive_with_reflex(f, (5., 0., 0.))
    assert state == 'SUCCEEDED' and math.hypot(x - 5., y) < 0.3
    assert f.detours >= 1 and min_gap > 0.
    assert not f.temp_obstacles or all(e > 0 for e, _ in f.temp_obstacles)
