import math
import pytest
from robot_navigation.pass_planner import PassConfig, PassPlanner, MODES


def rival(x, y, vx=0., vy=0.):
    return dict(x=x, y=y, yaw=math.atan2(vy, vx) if (vx or vy) else 0., length=.45, width=.3, vx=vx, vy=vy)


def test_default_off_and_modes():
    assert PassConfig().enabled is False and PassConfig().modes == MODES == ('opp', 'crab', 'front')


def test_no_conflict_when_the_rival_is_far_or_leaving():
    p = PassPlanner(PassConfig())
    assert not p.conflict((0, 0, 0), (6, 0), [rival(3, 4)])
    assert not p.conflict((0, 0, 0), (6, 0), [rival(3, 3, 0., 1.)])
    assert p.conflict((0, 0, 0), (6, 0), [rival(2.5, 0.2)])


def test_crab_action_is_limited_by_the_lock():
    cfg = PassConfig()
    crabs = [a for a in PassPlanner(cfg).actions() if a[0] == 'crab']
    assert crabs and all(a[2] == 0. for a in crabs)                                   # wz = 0
    assert max(abs(a[3]) / a[1] for a in crabs) == pytest.approx(math.tan(cfg.lock_rad))   # 0.28 m per metre forward
    opp = [a for a in PassPlanner(cfg).actions() if a[0] == 'opp']
    front = [a for a in PassPlanner(cfg).actions() if a[0] == 'front']
    assert max(abs(a[2]) for a in opp) == pytest.approx(1 / cfg.min_radius_m)
    assert max(abs(a[2]) for a in front) == pytest.approx(1 / cfg.front_radius_m) and all(a[3] == 0. for a in opp + front)


def test_never_returns_a_colliding_action_and_passes_a_slow_rival():
    p = PassPlanner(PassConfig())
    r = [rival(1.6, 0.0, .1, 0.)]                           # a slow walker straight ahead on our line, closing
    plan = p.plan((0, 0, 0), (6, 0), r, [])
    assert plan is not None
    v, k, vy, mode = plan
    assert mode in MODES
    cost = p.rollout_cost((0, 0, 0), (6, 0), (mode, v, k, vy), r, [])
    assert cost is not None
    straight = p.rollout_cost((0, 0, 0), (6, 0), ('opp', 1.0, 0., 0.), r, [])
    assert straight is None                                  # driving into it is a hard collision
    assert abs(k) > 0 or abs(vy) > 0                         # the plan moves sideways


def test_modes_can_be_restricted_and_no_plan_when_boxed_in():
    p = PassPlanner(PassConfig(modes=('opp',)))
    assert {a[0] for a in p.actions()} == {'opp'}
    pen = [(1.0, 0, math.pi / 2, 3., .3), (-1.0, 0, math.pi / 2, 3., .3), (0, 1.0, 0., 3., .3), (0, -1.0, 0., 3., .3)]
    assert p.plan((0, 0, 0), (6, 0), [rival(.7, 0.)], pen) is None      # a pen 2 m wide round us, a rival inside it
