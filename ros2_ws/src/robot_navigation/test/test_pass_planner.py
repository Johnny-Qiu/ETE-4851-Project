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


# ------------------------------------------------------------------ Friday crab dodge glue (goal_follower, 2026-12-10)
import json
from pathlib import Path
from robot_navigation.pass_planner import CrabDodge, FRIDAY_V5, crab_ok, lane_gap

POSTS = json.loads((Path(__file__).resolve().parents[1] / 'config' / 'event_posts.json').read_text())
BOXES = [(p['center'][0], p['center'][1], math.atan2(p['outward'][1], p['outward'][0]), p['depth_m'], p['width_m']) for p in POSTS]
ME, GOAL = (-3.0, 0.0, 0.0), (4.0, 0.0, 0.0)          # mid-field, far from every post lane and staging point


def track(x, y, vx=0., vy=0., length=.3, width=.2):
    # a confirmed moving track (T2 review fault 2: CrabDodge ignores tracks that are not)
    return dict(id=1, x=x, y=y, vx=vx, vy=vy, yaw=0., length=length, width=width, seen=True, known_post=False,
                grey_block=False, moving_for=2.)


def dodge_cmd(d, tracks, t=100., match_t=30., pose=ME, v_meas=1.0, safety=False, follower_v=1.0):
    for i in range(10, -1, -1):          # 1 s of straight history (CrabDodge dodges only a CTRV-predictable track)
        a = i * .1
        d.update_tracks(t - a, [dict(k, seen=t - a, x=k['x'] - k['vx'] * a, y=k['y'] - k['vy'] * a) for k in tracks])
    return d.command(t, match_t, pose, v_meas, GOAL, follower_v, 0., safety)


def test_friday_settings_are_v5_crab_only():
    d = CrabDodge(BOXES, POSTS)
    c = d.pp.cfg
    assert c.enabled and c.modes == ('crab',) and c.strict_trigger and c.hold_in_base and c.min_start_t == 20.
    assert (c.no_go_post_m, c.open_ground_m, c.end_clear_m) == (3.5, .35, .25)
    assert FRIDAY_V5['modes'] == ('crab',)


def test_crabs_past_a_slower_robot_ahead_going_our_way():
    d = CrabDodge(BOXES, POSTS)
    out = dodge_cmd(d, [track(-1.2, 0.05, .3)])
    assert out is not None
    v, k, vy = out
    assert v > 0 and k == 0. and vy != 0.                      # crab: heading held by base_node (wz = 0)
    assert abs(vy) <= v * math.tan(d.pp.cfg.lock_rad) + 1e-9
    assert crab_ok(True, v, vy) and not crab_ok(False, v, vy)


def test_crabs_round_an_oncoming_robot():
    d = CrabDodge(BOXES, POSTS)
    out = dodge_cmd(d, [track(0.0, 0.05, -.8)])
    assert out is not None and out[2] != 0.


def test_no_dodge_for_a_stationary_robot_before_20_s_stale_tracks_or_near_staging():
    assert dodge_cmd(CrabDodge(BOXES, POSTS), [track(-1.2, 0.05)]) is None                     # stationary = neither case
    assert dodge_cmd(CrabDodge(BOXES, POSTS), [track(-1.2, 0.05, .3)], match_t=10.) is None     # min_start_t 20 s
    d = CrabDodge(BOXES, POSTS)
    d.update_tracks(90., [track(-1.2, 0.05, .3)])
    assert d.command(100., 30., ME, 1.0, GOAL, 1.0, 0., False) is None                       # 10 s old tracks
    st = POSTS[0]['staging']
    near = (st[0] - 2.5 * POSTS[0]['outward'][0], st[1] - 2.5 * POSTS[0]['outward'][1], 0.)
    assert not CrabDodge(BOXES, POSTS).may_pass(near)
    assert CrabDodge(BOXES, POSTS).may_pass(ME)
    assert lane_gap(POSTS[0]['staging'][:2], POSTS[0]) == pytest.approx(0., abs=1e-9)


def test_reflex_stop_while_passing_hands_back_and_latches():
    d = CrabDodge(BOXES, POSTS)
    assert dodge_cmd(d, [track(-1.2, 0.05, .3)]) is not None and d.pp.state != 'IDLE'
    assert dodge_cmd(d, [track(-1.2, 0.05, .3)], t=100.05, match_t=30.05, safety=True) is None
    assert d.pp.state == 'IDLE' and d.pp.latched_until > 30.05
    assert dodge_cmd(d, [track(-1.2, 0.05, .3)], t=101., match_t=31.) is None                # latched for latch_s
