from robot_navigation.race_audit import tape_stop


def test_coast_and_creep_are_separate_and_both_travel_signs_agree():
    for direction, state in ((1, 'TURN'), (-1, 'FINISH')):
        samples = [dict(t=t, s=direction*s, speed=v, state=state, reason=reason)
                   for t, s, v, reason in (
                       (1., 9.6, 1., 'J7 far-edge brake trigger'),
                       (1.4, 9.8, .02, 'coasting to stop'),
                       (1.6, 9.8, 0., 'creep beyond tape far edge'),
                       (1.8, 9.82, .1, 'coasting to stop'),
                       (2., 9.83, 0., 'coasting to stop'))]
        report = tape_stop(samples, state, direction*10., .17, direction)
        assert abs(report['initial_coast_distance_m'] - .2) < 1e-9
        assert abs(report['first_rest_far_edge_overshoot_m'] + .03) < 1e-9
        assert abs(report['creep_command_duration_s'] - .2) < 1e-9
        assert report['creep_command_pulses'] == 1


def test_unobserved_phase_or_rest_is_not_reported_as_zero():
    assert tape_stop([], 'TURN', 10., .17, 1) is None
    report = tape_stop([dict(t=1., s=9., speed=1., state='TURN', reason='release')],
                       'TURN', 10., .17, 1)
    assert report['initial_coast_distance_m'] is None
    assert report['first_rest_far_edge_overshoot_m'] is None
