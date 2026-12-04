"""python -m pytest -q simulation/match2d"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from match2d import (GoalFollower, CarConfig, Car, Match, MatchConfig, dubins_paths, sample_path,  # noqa: E402
                     seg_hits_box, wrap)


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
