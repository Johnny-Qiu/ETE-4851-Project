"""Temporal moving-target policy fixtures; no navigation/ROS or hit oracle."""
import math

from robot_navigation.events import Hunter, Observation, Track, corners, exterior_gap
from robot_navigation.hunter import SEARCH_RING, spiral_points


def test_intercept_leads_a_crossing_target_and_rejects_a_stale_track():
    hunter = Hunter(length=.34, width=.24)
    hunter.close_m = 0.  # longer-range lead; close-range pursuit has its own test
    target = Track('crossing', 6., 3., vy=.5, seen=80., moving_for=2.)
    decision = hunter.tick(Observation(80., (2., 2., 0.), tracks=[target]))
    assert decision.state == 'INTERCEPT'
    # Lead the northbound crossing rather than aim along its current bearing.
    assert decision.goal[2] > math.atan2(1., 4.) + .1
    assert decision.goal[1] > target.y
    assert decision.beep_s == 0.
    stale = hunter.tick(Observation(80.4, (2., 2., 0.), tracks=[target]))
    # A stale track is never shot at; it is chased on its dead-reckoned line
    # (REACQUIRE) for memory_s, then the search resumes.
    assert stale.state == 'REACQUIRE' and stale.beep_s == 0.
    assert stale.goal[1] > target.y
    later = hunter.tick(Observation(80. + hunter.memory_s + .1, (2., 2., 0.), tracks=[target]))
    assert later.state == 'GUARD' and later.beep_s == 0.   # no target: back to the late guard (from 75 s)


def test_parked_target_in_range_is_shot_without_waiting_for_it_to_move():
    # hunter_01/02 seed 20261201: stopped at stand-off ~0.19 m from a parked
    # Evader and held fire ~5 s because the gap never shrank.
    hunter = Hunter(length=.34, width=.28)
    target = Track('parked', 3., 2., seen=0., length=.4, width=.25)
    clear = lambda a, b: True
    states = []
    for step in range(3):
        now = 82. + step / 25
        target.seen = now
        states.append(hunter.tick(Observation(now, (2.43, 2., 0.), tracks=[target], line_of_sight=clear)).state)
    assert 'SHOOT' in states
    # A moving target holding a steady gap still needs to close first.
    hunter = Hunter(length=.34, width=.28)
    for step in range(3):
        now = 82. + step / 25
        moving = Track('pacing', 3. + .02 * step, 2., vx=.5, seen=now, moving_for=2.)
        decision = hunter.tick(Observation(now, (2.43 + .02 * step, 2., 0.), tracks=[moving], line_of_sight=clear))
        assert decision.state != 'SHOOT'


def test_fleeing_target_is_cut_off_on_its_way_into_the_opposite_zone():
    # Hid in zone I, now fleeing west through zone IV toward zone III: it must
    # cross x=0 at y=-1.5. Block that path instead of trailing it.
    hunter = Hunter(length=.34, width=.28)
    hunter.close_m = 0.  # cut-off geometry; close-range pursuit has its own test
    hunter.hidden_zone['flee'] = (1, 1)
    target = Track('flee', 3., -1.5, vx=-.8, seen=80., moving_for=2.)
    goal = hunter.tick(Observation(80., (2., .5, -1.57), tracks=[target])).goal
    assert abs(goal[1] + 1.5) < 1e-6 and 0. <= goal[0] < target.x
    # Arrive along our travel direction (Ackermann-reachable), not turned to face it.
    assert abs(goal[2] - math.atan2(goal[1] - .5, goal[0] - 2.)) < 1e-6
    # Small track motion keeps the active goal (no cancel/stop/replan churn).
    target = Track('flee', 2.92, -1.47, vx=-.8, seen=80.1, moving_for=2.)
    assert hunter.tick(Observation(80.1, (2., .45, -1.57), tracks=[target])).goal == goal


def test_runner_is_met_on_its_line_of_travel_well_before_its_safe_zone():
    # hunter_demo_post_hide: bolted from the post_3 pocket (zone IV), running
    # north up the side of the field toward zone II. Meet it on that side as
    # early as we can reach it, not at its y=0 / x=0 crossings.
    hunter = Hunter(length=.34, width=.28)
    assert hunter.preempt_goals
    hunter.hidden_zone['flee'] = (1, -1)
    target = Track('flee', 9.6, -6., vy=.8, seen=73., moving_for=2.)
    goal = hunter.tick(Observation(73., (5., -5., .1), tracks=[target])).goal
    assert abs(goal[0] - 9.6) < 1e-6 and -6. < goal[1] < 0.
    # Reachable before it gets there with the planning speed.
    eta = (math.hypot(goal[0] - 5., goal[1] + 5.) - hunter.reach_m) / hunter.intercept_speed + hunter.replan_s
    assert eta <= (goal[1] + 6.) / .8 + 1e-6


def test_target_fleeing_sideways_through_a_side_zone_is_still_cut_off():
    # hunter_flee_mirror_fast: hid in zone II, runs east along y=4 through
    # zone I before turning south into zone IV. Guard its y=0 crossing, do not
    # chase ahead along y=4.
    hunter = Hunter(length=.34, width=.28)
    hunter.hidden_zone['flee'] = (-1, 1)
    target = Track('flee', .8, 4., vx=.8, seen=72., moving_for=2.)
    goal = hunter.tick(Observation(72., (-.5, .8, 1.5), tracks=[target])).goal
    # Toward its y=0 crossing below it, not chasing ahead along y=4.
    assert goal[1] < 3. and abs(goal[0] - target.x) < .5


def test_search_goes_around_the_ring_without_returning_to_the_centre():
    hunter = Hunter(SEARCH_RING, length=.34, width=.28)
    hunter.guard_from_s = math.inf   # the tour itself, without the late guard
    pose = (4., 3., 0.)
    goals = []
    for step in range(4):
        goal = hunter.tick(Observation(80. + step, pose)).goal
        goals.append(goal[:2])
        pose = (*goal[:2], goal[2])  # arrive
    assert goals[0] == (5., 5.)          # nearest viewpoint first
    assert all(math.hypot(*g) > 5. for g in goals)  # never back to the origin
    assert len(set(goals)) == 4          # every zone in turn


def test_parked_target_is_approached_from_its_nearer_centreline():
    # Parked at (4, 1.5): y=0 is its nearest way out, so stand south of it,
    # facing north, between it and that line; not head-on from the origin.
    hunter = Hunter(length=.34, width=.28)
    target = Track('parked', 4., 1.5, seen=70., yaw=math.pi)
    goal = hunter.tick(Observation(70., (0., 0., 0.), tracks=[target])).goal
    assert abs(goal[0] - 4.) < 1e-6 and goal[1] < 1.5 and abs(goal[2] - math.pi / 2) < 1e-6
    gap = exterior_gap(corners(goal, .34, .28), corners((*target.xy, target.yaw), target.length, target.width))
    assert .2 < gap < .4
    # Mirror in zone II nearer x=0: east of it, facing west.
    hunter = Hunter(length=.34, width=.28)
    target = Track('parked', -1.5, 4., seen=70.)
    goal = hunter.tick(Observation(70., (0., 0., 0.), tracks=[target])).goal
    assert goal[0] > -1.5 and abs(goal[1] - 4.) < 1e-6 and abs(abs(goal[2]) - math.pi) < 1e-6


def test_search_starts_with_the_zone_the_hunter_faces():
    for yaw, first in ((-math.pi / 4, (5., -5.)), (3 * math.pi / 4, (-5., 5.)), (math.pi / 4, (5., 5.))):
        hunter = Hunter(SEARCH_RING, length=.34, width=.28)
        hunter.guard_from_s = math.inf
        assert hunter.tick(Observation(80., (0., 0., yaw))).goal[:2] == first


def test_cinder_block_is_never_a_target():
    hunter = Hunter(length=.34, width=.28)
    block = Track('cover_0', 2.6, 2., seen=80., length=.41, width=.2, grey_block=True)
    for step in range(3):
        now = 80. + step / 25
        block.seen = now
        decision = hunter.tick(Observation(now, (2.2, 2., 0.), tracks=[block], line_of_sight=lambda a, b: True))
        assert decision.state in ('SEARCH', 'GUARD') and not decision.beep_s


def test_untagged_lidar_track_on_a_known_block_is_never_shot():
    # CoppeliaSim C2 2026-12-08 hunter seeds 1-6: the LiDAR tracker never sets
    # grey_block, so the Hunter shot three times at the zone III block face.
    block = (-6.096, -.6096, 1.5708, .4064, .2032)
    face = Track('t7', -5.99, -.55, seen=80., length=.3, width=.05)
    hunter = Hunter(length=.34, width=.28, blocks=[block])
    for step in range(30):
        now = 80. + step / 25
        face.seen = now
        decision = hunter.tick(Observation(now, (-5.45, -.35, math.pi), tracks=[face], line_of_sight=lambda a, b: True))
        assert decision.state in ('SEARCH', 'GUARD') and not decision.beep_s
    # The same track off the block is still a target.
    near = Track('t8', -5.5, .9, seen=81.3, length=.3, width=.2)
    assert Hunter(length=.34, width=.28, blocks=[block]).tick(
        Observation(81.3, (-5.45, -.35, math.pi), tracks=[near])).state == 'INTERCEPT'


def test_goal_is_held_unless_the_target_jumps():
    hunter = Hunter(length=.34, width=.28)
    first = hunter.steady((1., 0., 0.), 80.)
    assert hunter.steady((1.6, 0., 0.), 81.) == first      # 0.6 m within the hold
    assert hunter.steady((1.6, 0., 0.), 82.1) != first     # hold expired
    held = hunter.goal
    assert hunter.steady((1.6, 2., 0.), 82.5) != held       # a 2 m jump is not held


def test_target_moving_away_from_its_safe_zone_is_still_led():
    hunter = Hunter(length=.34, width=.28)
    target = Track('wander', 3., 3., vx=.5, seen=80., moving_for=2.)
    goal = hunter.tick(Observation(80., (1., 1., 0.), tracks=[target])).goal
    assert goal[0] > target.x - 1.  # toward/ahead of the target, not back at the origin


def test_moving_closing_gap_with_occlusion_and_track_dropout():
    # Scenario dimensions, not new robot measurements. For these aligned
    # rectangles the independently known exterior gap is centre distance-.37.
    hunter = Hunter(length=.34, width=.24, feedback_rate_hz=25)
    hunter.shot_back_m = 0.  # exact track centre here; shot_back_m corrects the LiDAR face-centroid bias
    shots = []
    saw_blocked_closing_gap = saw_dropout_hold = False
    for step in range(201):
        now = 80. + step / 25
        target_x = 3.3 - .1 * (now - 80.)
        gap = target_x - 2. - (.34 + .4) / 2
        clear = not (85. <= now < 85.8)
        dropped = 85.9 <= now < 86.16
        track = Track('approaching', target_x, 2., vx=-.1,
                      seen=now - (.4 if dropped else 0.),
                      length=.4, width=.25, moving_for=2.)
        decision = hunter.tick(Observation(
            now, (2., 2., 0.), tracks=[track],
            line_of_sight=lambda a, b: clear))
        if not clear and gap < .4:
            saw_blocked_closing_gap = True
            assert decision.beep_s == 0.
        if dropped and shots and now - shots[-1][0] < .58:
            saw_dropout_hold = True
            assert decision.state == 'SHOT_WAIT'
            assert decision.velocity == (0., 0.)
        if decision.beep_s:
            assert clear and not dropped
            assert decision.beep_s == .5
            assert decision.velocity == (0., 0.)
            assert 0. < gap < (.4, .3, .2)[len(shots)]
            if shots:
                assert now - shots[-1][0] >= .58 - 1e-9
            shots.append((now, gap))
    assert saw_blocked_closing_gap and saw_dropout_hold
    assert len(shots) == 3
    assert shots[0][1] - shots[1][1] >= .08
    # A beep requests a shot; it does not fabricate referee confirmation.
    assert hunter.tick(Observation(88.1, (2., 2., 0.))).result != 'valid_hit'


def test_default_search_spirals_out_from_ahead_of_the_hunter():
    for yaw in (0., math.pi / 2, -3 * math.pi / 4):
        hunter = Hunter(length=.34, width=.28)
        hunter.guard_from_s = math.inf   # the spiral itself, without the late guard
        pose = (0., 0., yaw)
        goals = []
        for step in range(12):
            goal = hunter.tick(Observation(64. + step, pose)).goal
            goals.append(goal)
            pose = goal  # arrive
        first = goals[0]
        assert math.hypot(*first[:2]) < 2.5  # starts close to the origin
        assert abs(math.atan2(first[1], first[0]) - yaw) < 1e-6  # straight ahead
        radii = [math.hypot(*g[:2]) for g in goals]
        assert all(b > a for a, b in zip(radii, radii[1:]))  # outward
        assert all(max(abs(v) for v in g[:2]) < 14. for g in goals)  # never the perimeter


def test_spiral_comes_back_in_toward_the_centre():
    pts = spiral_points(r0=1.5, dr=3., per_turn=6, r_max=11.)
    radii = [math.hypot(*p) for p in pts]
    peak = radii.index(max(radii))
    assert max(radii) <= 11. and radii[-1] < 3.
    assert all(b < a for a, b in zip(radii[peak:], radii[peak + 1:]))


def test_reacquired_evader_keeps_the_zone_it_hid_in():
    # Hid in zone I, ran west behind cover, comes back as a new track id
    # already across x=0: its goal is still zone III, not zone II's opposite.
    hunter = Hunter(length=.34, width=.28)
    first = Track('a', 1., 3., vx=-1., seen=80., moving_for=2.)
    hunter.tick(Observation(80., (3., 0., math.pi), tracks=[first]))
    assert hunter.tick(Observation(81., (3., 0., math.pi))).state == 'REACQUIRE'
    again = Track('b', -.8, 3., vx=-1., seen=82., moving_for=2.)
    hunter.tick(Observation(82., (2., 0., math.pi), tracks=[again]))
    assert hunter.hidden_zone['b'] == (1, 1)


def test_close_moving_target_is_chased_directly_without_the_goal_hold():
    # Within close_m a moving Evader is chased close_lead_s ahead of it, and
    # the goal follows it every close_replan_s instead of the 2 s hold.
    hunter = Hunter(length=.34, width=.28)
    hunter.close_lead_s = .5  # fixed lead; the computed lead is tested below
    hunter.hidden_zone['e'] = (1, 1)
    pose = (1., 1., 0.)
    target = Track('e', 2.5, 1., vy=1., seen=80., moving_for=2.)
    goal = hunter.tick(Observation(80., pose, tracks=[target])).goal
    lead = (2.5, 1. + hunter.close_lead_s)
    assert math.hypot(goal[0] - lead[0], goal[1] - lead[1]) < .6
    assert abs(goal[2] - math.atan2(lead[1] - pose[1], lead[0] - pose[0])) < 1e-6
    target = Track('e', 2.5, 1.5, vy=1., seen=80.5, moving_for=2.)
    moved = hunter.tick(Observation(80.5, pose, tracks=[target])).goal
    assert moved[1] > goal[1] + .3  # followed it, no 2 s hold


def test_close_pursuit_aims_at_a_reachable_point_ahead_of_the_target():
    # Default lead: the earliest point on its line within reach, so the goal
    # is ahead of it (not at it), and nearer the faster it is crossing.
    hunter = Hunter(length=.34, width=.28)
    hunter.hidden_zone['e'] = (1, 1)
    target = Track('e', 3., 1., vy=1., seen=80., moving_for=2.)
    goal = hunter.tick(Observation(80., (1., 1., 0.), tracks=[target])).goal
    assert goal[1] > target.y + .2
    assert goal[1] < target.y + 2. * 1. + .1  # within the 2 s cap


def test_tail_chase_goal_stays_far_enough_ahead_not_to_brake():
    # Nav2 slows toward its goal: in a tail chase the goal is slid on along the
    # Evader's motion to close_goal_min_m from us (match2d juker seed 5000:
    # trailed a 0.92 m/s Evader at ~0.9 m to its safe zone).
    hunter = Hunter(length=.34, width=.28)
    hunter.hidden_zone['e'] = (-1, -1)
    pose = (0., 0., 0.)
    away = Track('e', 1., 0., vx=1., seen=80., moving_for=2.)
    goal = hunter.tick(Observation(80., pose, tracks=[away])).goal
    assert math.hypot(*goal[:2]) >= hunter.close_goal_min_m - 1e-6
    assert abs(goal[1]) < 1e-6 and goal[0] > away.x   # on its line, ahead of it
    # Not a tail chase (too slow, or crossing): the goal is not pushed.
    for i, other in enumerate((Track('s', 1., 0., vx=.3, seen=81., moving_for=2.),
                               Track('c', 1., 0., vy=1., seen=82., moving_for=2.))):
        hunter = Hunter(length=.34, width=.28)
        hunter.hidden_zone[other.id] = (-1, -1)
        goal = hunter.tick(Observation(other.seen, pose, tracks=[other])).goal
        assert math.hypot(*goal[:2]) < hunter.close_goal_min_m


def test_late_guard_loops_the_centre_and_still_chases_a_seen_target():
    hunter = Hunter(length=.34, width=.24)
    hunter.guard_from_s = 80.
    assert hunter.tick(Observation(70., (4., 4., 0.))).state == 'SEARCH'
    pose = (3., 0., math.pi / 2)   # heading anticlockwise round the centre
    d = hunter.tick(Observation(81., pose))
    assert d.state == 'GUARD' and abs(math.hypot(*d.goal[:2]) - hunter.guard_r) < 1e-6
    # The first point is ahead of us and the loop keeps our turning direction.
    assert d.goal[1] > 0 and math.cos(d.goal[2] - math.atan2(d.goal[1], d.goal[0]) - math.pi / 2) > .99
    target = Track('evader', 6., -6., vx=-.8, vy=.8, seen=82., moving_for=2.)
    assert hunter.tick(Observation(82., pose, tracks=[target])).state == 'INTERCEPT'


def test_outward_guard_holds_axis_stations_facing_out():
    # laptop T3 (off by default): stations on the axes, faced outward, held guard_dwell_s, then the next one
    hunter = Hunter()
    hunter.guard_outward, hunter.guard_out_r, hunter.guard_dwell_s = True, 1., 4.
    d = hunter.tick(Observation(80., (0., 0., 0.)))
    assert d.state == 'GUARD' and d.goal[:2] == (1., 0.) and d.goal[2] == 0.
    d = hunter.tick(Observation(81., (1.1, 0., 0.)))          # reached: hold still
    assert d.state == 'GUARD' and d.goal is None and d.velocity == (0., 0.)
    d = hunter.tick(Observation(85.2, (1.1, 0., 0.)))         # dwell over: next station, faced outward
    assert abs(d.goal[0]) < 1e-9 and abs(abs(d.goal[1]) - 1.) < 1e-9 and abs(abs(d.goal[2]) - math.pi / 2) < 1e-9
    assert Hunter().guard_outward is False
