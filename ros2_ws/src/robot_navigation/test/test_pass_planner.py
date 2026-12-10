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


def _drive(planner, rv, goal=(12., 0.), t_end=14.):
    """Kinematic car on the planner's commands (crab plant) past a rival; returns (max |offset|, final offset, steps used)."""
    x, y, th, t, dt = 0., 0., 0., 0., 0.05
    off = 0.
    while t < t_end:
        rvs = [dict(rv, x=rv['x'] + rv['vx'] * t, y=rv['y'] + rv['vy'] * t)]
        out = planner.step(t, (x, y, th), goal, 1.0, rvs, [], [])
        v, k, vy = (1.0, 0., 0.) if out is None else out[:3]
        x += (v * math.cos(th) - vy * math.sin(th)) * dt
        y += (v * math.sin(th) + vy * math.cos(th)) * dt
        th += v * k * dt
        off = max(off, abs(y))
        t += dt
        if x > goal[0] - 1:
            break
    return off, y, planner.used


def test_pass_state_machine_sizes_the_offset_returns_and_hands_back():
    p = PassPlanner(PassConfig(enabled=True))
    off, final, used = _drive(p, rival(4.0, 0.0, .3, 0.))
    need = .3 / 2 + .3 / 2 + .3                              # rival width/2 + our width/2 + margin
    assert used > 0 and p.passes == 1 and p.aborts == 0
    assert need - .12 < off < need + .25                     # sized to the rival, not a fixed sidestep
    assert abs(final) < .15 and p.state == 'IDLE'            # back on the path, handed back


def test_the_fixed_offset_arm_and_the_latch():
    p = PassPlanner(PassConfig(enabled=True, fixed_offset_m=.9))
    off, _, _ = _drive(p, rival(4.0, 0.0, .3, 0.))
    assert off > .8
    p.latch(0.)
    assert p.step(1., (0, 0, 0), (6, 0), 1., [rival(2., 0.)], [], []) is None      # latched for 5 s
    assert p.aborts == 0 or p.state == 'IDLE'


def test_no_pass_within_two_metres_of_a_post_and_off_by_default():
    assert PassPlanner(PassConfig()).step(0., (0, 0, 0), (6, 0), 1., [rival(2., 0.)], [], []) is None
    p = PassPlanner(PassConfig(enabled=True))
    assert p.step(0., (0, 0, 0), (6, 0), 1., [rival(2., 0.)], [], [(1.0, 1.0)]) is None
