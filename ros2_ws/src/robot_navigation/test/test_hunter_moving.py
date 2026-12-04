"""Temporal moving-target policy fixtures; no navigation/ROS or hit oracle."""
import math

from robot_navigation.events import Hunter, Observation, Track


def test_intercept_leads_a_crossing_target_and_rejects_a_stale_track():
    hunter = Hunter(length=.34, width=.24)
    target = Track('crossing', 6., 3., vy=.5, seen=80., moving_for=2.)
    decision = hunter.tick(Observation(80., (2., 2., 0.), tracks=[target]))
    assert decision.state == 'INTERCEPT'
    # Lead the northbound crossing rather than aim along its current bearing.
    assert decision.goal[2] > math.atan2(1., 4.) + .1
    assert decision.goal[1] > target.y
    assert decision.beep_s == 0.
    stale = hunter.tick(Observation(80.4, (2., 2., 0.), tracks=[target]))
    assert stale.state == 'SEARCH'
    assert stale.beep_s == 0.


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


def test_moving_closing_gap_with_occlusion_and_track_dropout():
    # Scenario dimensions, not new robot measurements. For these aligned
    # rectangles the independently known exterior gap is centre distance-.37.
    hunter = Hunter(length=.34, width=.24, feedback_rate_hz=25)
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
