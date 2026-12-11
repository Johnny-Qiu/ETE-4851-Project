"""TRADER_NEAR_BEEP_M (Johnny 2026-12-11): within 1.5 m of an unvisited post's opening -> beep, count it, next post."""
import json
from pathlib import Path
from unittest import mock

from robot_navigation.event_common import Observation
from robot_navigation.trader import TradingPost

ROOT = Path(__file__).resolve().parents[4]
POSTS = json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())
BY = {p['id']: p for p in POSTS}


def core(m='1.5'):
    with mock.patch.dict('os.environ', {'TRADER_NEAR_BEEP_M': m}):
        return TradingPost((0, 0), POSTS, prestage_distance_m=None)


def test_off_by_default():
    with mock.patch.dict('os.environ', {'TRADER_NEAR_BEEP_M': ''}):
        assert TradingPost((0, 0), POSTS).near_beep_m is None


def test_far_from_posts_no_beep():
    c = core()
    d = c.tick(Observation(1., (0., 0., 0.)))
    assert d.beep_s == 0 and not c.visited


def test_within_1_5_m_beeps_counts_and_moves_on():
    c = core()
    first = c.order[0]
    ox, oy = BY[first]['opening']; nx, ny = BY[first]['outward']
    pose = (ox + nx * 1.2, oy + ny * 1.2, 0.)
    d = c.tick(Observation(5., pose))
    assert (d.state, d.beep_s) == ('BEEP', .5)
    assert first in c.visited and first not in c.order
    assert c.tick(Observation(5.3, pose)).state == 'BEEP'          # holds still through the beep
    d = c.tick(Observation(5.6, pose))
    assert d.state != 'BEEP' and c.order and c.order[0] != first   # on to the next post


def test_each_post_beeps_once():
    c = core()
    first = c.order[0]
    ox, oy = BY[first]['opening']; nx, ny = BY[first]['outward']
    pose = (ox + nx * 1.0, oy + ny * 1.0, 0.)
    c.tick(Observation(5., pose)); c.tick(Observation(5.6, pose))
    assert sum(1 for t in (6., 7., 8.) if c.tick(Observation(t, pose)).beep_s) == 0
