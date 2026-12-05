"""python -m pytest -q simulation/match2d"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from match2d import (GoalFollower, CarConfig, Car, DiffFollower, Match, MatchConfig, Sensor, Tracker,  # noqa: E402
                     dubins_paths, opponent_config, point_in_box, sample_path, seg_hits_box, wrap)


def test_dubins_endpoints_reach_goal():
    R = 0.55
    for goal in ((3, 1, 2.0), (-2, -2, -1.0), (0.5, 0, math.pi)):
        for length, segs in dubins_paths((0, 0, 0), goal, R):
            end = sample_path((0, 0, 0), segs, R)[-1]
            assert math.hypot(end[0] - goal[0], end[1] - goal[1]) < 0.02
            assert abs(wrap(end[2] - goal[2])) < 0.02


def test_follower_parks_within_evader_tolerance():
    car = Car('c', CarConfig())
    nav = GoalFollower(car.cfg)
    goal = (-3.0, 2.5, -0.7)
    nav.set_goal(goal)
    for _ in range(1200):
        v, k = nav.command(car.pose, car.v, None, [])
        car.step(v, k, 0.05)
    assert math.hypot(car.pose[0] - goal[0], car.pose[1] - goal[1]) < 0.15  # Evader DEPLOY -> HIDE gate
    assert abs(wrap(car.pose[2] - goal[2])) < 0.15
    assert abs(car.v) < 0.03


def test_occlusion():
    assert seg_hits_box((-1, 0), (1, 0), (0, 0, 0, 0.4, 0.2))
    assert not seg_hits_box((-1, 1), (1, 1), (0, 0, 0, 0.4, 0.2))


def test_match_is_deterministic_and_finishes():
    a, b = Match(MatchConfig(seed=4)), Match(MatchConfig(seed=4))
    assert a.run() == b.run() and a.t == b.t
    assert a.result in ('hunter_wins_hit', 'evader_wins_extracted', 'hunter_wins_timeout',
                        'evader_wins_three_misses', 'hunter_out_of_bounds', 'evader_out_of_bounds')


def test_evader_deploys_in_time():
    for seed in range(5):
        m = Match(MatchConfig(seed=seed))
        m.run()
        assert any('DEPLOY -> HIDE' in e for _, e in m.events), seed


def test_diff_drive_spins_in_place_and_reaches_goals_around_a_block():
    cfg = CarConfig(drive='diff', length=.3, width=.3, max_speed=1.0, min_turn_radius=.15)
    car = Car('h', cfg)
    car.step(0., 0., .05, target_w=2.5)
    assert car.v == 0 and car.pose[2] > .1          # turned without moving
    block = [(1.5, 0., 0., .41, .2)]
    for goal in ((-2., 0., None), (3., 0., None)):  # behind it; past a block in the way
        car, nav = Car('h', cfg), DiffFollower(cfg)
        nav.set_goal(goal)
        for _ in range(300):
            v, k, w = nav.command(car.pose, car.v, None, block)
            car.step(v, k, .05, w)
            assert not any(point_in_box(c, b) for c in car.footprint() for b in block)
        assert math.dist(car.pose[:2], goal[:2]) < .2


def test_sensor_field_of_view_and_confirmation():
    cfg = MatchConfig()
    front = Tracker(None, cfg, (Sensor(10., 180.),))
    assert front.visible((0, 0), (3, 0), [], heading=0.)
    assert not front.visible((0, 0), (-3, 0), [], heading=0.)   # behind a front-180 LiDAR
    assert not front.visible((0, 0), (11, 0), [], heading=0.)
    slow = Tracker(None, cfg, (Sensor(6., 360., .5),))
    assert slow.confirm_s == .5


def test_opponent_profiles_build_and_finish():
    for opp in ('twin', 'typical', 'strong'):
        m = Match(opponent_config(opp, seed=3))
        assert m.run()
    m = Match(opponent_config('strong', seed=3))
    assert m.hunter.cfg.drive == 'diff' and m.hunter.cfg.max_speed > m.evader.cfg.max_speed
