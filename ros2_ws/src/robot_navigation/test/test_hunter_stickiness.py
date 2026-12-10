"""Hunter target stickiness (target_hold_s, default off): ground-clutter tracks must not flip the target every tick."""
from robot_navigation.events import Hunter, Observation, Track


def obs(now, tracks):
    return Observation(now=now, pose=(0., 0., 0.), tracks=tracks)


def still(tid, x, y, now):
    return Track(tid, x, y, 0., 0., seen=now, length=.3, width=.2)


def targets(hold, frames):
    h = Hunter(); h.target_hold_s = hold; out = []
    for now, tracks in frames:
        h.tick(obs(now, tracks)); out.append(h.lost.id)
    return out


def flicker():
    """Two still tracks 5 m out whose nearer one alternates each tick."""
    return [(64 + .1 * k, [still('a', 5., 1. + .2 * (k % 2), 64 + .1 * k), still('b', 5., -1.1, 64 + .1 * k)])
            for k in range(10)]


def test_off_by_default_follows_the_best_track():
    assert Hunter().target_hold_s == 0
    assert set(targets(0., flicker())) == {'a', 'b'}


def test_hold_keeps_the_first_target():
    assert set(targets(2., flicker())) == {'a'}


def test_clearly_nearer_track_takes_over():
    now = 64.1
    assert targets(2., [(64., [still('a', 6., 0., 64.)]),
                        (now, [still('a', 6., 0., now), still('b', 3., 0., now)])]) == ['a', 'b']


def test_unseen_target_is_kept_briefly_then_dropped():
    frames = [(64., [still('a', 5., 1., 64.)])]
    frames += [(64 + .1 * k, [still('b', 5., -2., 64 + .1 * k)]) for k in range(1, 8)]
    got = targets(2., frames)
    assert got[4] == 'a' and got[-1] == 'b'


def test_new_id_at_the_same_place_is_the_same_target():
    now = 64.1
    h = Hunter(); h.target_hold_s = 2.
    h.tick(obs(64., [still('a', 5., 1., 64.)]))
    h.tick(obs(now, [still('a2', 5.1, 1., now), still('b', 4.9, -1., now)]))
    assert h.target_id == 'a2' and h.target_time == 64.
