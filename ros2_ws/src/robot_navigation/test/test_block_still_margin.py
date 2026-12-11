"""Grass 12-11: block tracks 0.3-0.6 m off their map spot are still blocks; a robot moving next to a block is not."""
from robot_navigation.event_common import Track, on_block_track

BLOCK = [(6.096, .6096, 1.5708, .4064, .2032)]  # ccw zone I: long side across the x axis


def test_still_track_half_metre_off_is_the_block():
    assert on_block_track(Track('b', 5.95, .25), BLOCK)        # 12-11 ahead block, face seen 0.36 m off
    assert on_block_track(Track('b', 5.70, 1.10), BLOCK)       # 0.4 / 0.5 m off
    assert not on_block_track(Track('b', 5.0, .61), BLOCK)     # 1.1 m in front of it: not the block


def test_noisy_still_velocity_is_still_the_block():
    assert on_block_track(Track('b', 5.95, .25, vx=.35, moving_for=.4), BLOCK)


def test_moving_robot_next_to_block_stays_a_robot():
    assert not on_block_track(Track('r', 5.70, 1.10, vx=.6, moving_for=1.5), BLOCK)
    assert on_block_track(Track('r', 6.0, .61, vx=.6, moving_for=1.5), BLOCK)   # on the footprint itself
