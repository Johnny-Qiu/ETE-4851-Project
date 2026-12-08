"""Regressions for the Friday field and independent scoring."""
import math
import random
import sys

import pytest
from PIL import Image

from event3_scenarios import ROOT, friday_scenario, write_friday_geofence_map

sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_navigation'))
from robot_navigation.friday_referee import FridayReferee


def opponent(x, y, *, state='HIDE', **fields):
    return dict(active=True, x=x, y=y, yaw=0., vx=0., vy=0., state=state, **fields)


@pytest.mark.parametrize('seed', range(10))
def test_friday_layout_and_hunter_heading_are_paired(seed):
    our_evader = friday_scenario('evader', seed, .17)
    our_hunter = friday_scenario('hunter', seed, .30)
    assert our_evader['covers'] == our_hunter['covers']
    assert len(our_evader['covers']) == 4
    assert our_hunter['block_layout'] == random.Random(f'coin/{seed}').choice(('ccw', 'cw'))
    assert our_hunter['start_pose'][2] == our_evader['opponent']['parked_yaw']
    assert len(our_hunter['opponent']['sensor_obstacles']) == 16
    for cover in our_hunter['covers']:
        assert sorted((abs(cover['x']), abs(cover['y']))) == [.6096, 6.096]


def test_static_map_marks_each_physical_block_and_preserves_posts(tmp_path):
    scenario = friday_scenario('hunter', 3, .17)
    base = ROOT / 'simulation/coppeliasim/maps/events34_geofence.yaml'
    output = write_friday_geofence_map(base, tmp_path, scenario)
    assert output.is_file()
    with Image.open(base.with_suffix('.pgm')) as original, Image.open(output.with_suffix('.pgm')) as seeded:
        assert seeded.size == original.size
        assert seeded.getpixel((320, 320)) == original.getpixel((320, 320))
        assert seeded.getpixel((475, 164)) == original.getpixel((475, 164))
        for block in scenario['covers']:
            pixel = (math.floor((block['x'] + 16.) / .05), 639 - math.floor((block['y'] + 16.) / .05))
            assert original.getpixel(pixel) != 0 and seeded.getpixel(pixel) == 0


def referee(role, covers=()):
    return FridayReferee(role, (.4, .25), friday_scenario(role, 1, .17)['opponent'], [], covers)


def test_our_hunter_scores_one_beep_after_it_completes():
    report = referee('hunter')
    target = opponent(4., 4., hide_s=15.)
    pose = (3.3, 4., 0.)
    report.beep(66., .5, pose, target)
    report.tick(66.49, pose, 0., 'SHOT_WAIT', target)
    assert report.result is None
    report.tick(66.5, pose, 0., 'DONE', target)
    assert report.result == 'hunter_wins_hit'
    assert report.beeps[0]['gap_m'] == pytest.approx(.3)


def test_blocked_shots_are_counted_as_misses():
    cover = [[(3.57, 3.9), (3.73, 3.9), (3.73, 4.1), (3.57, 4.1)]]
    report = referee('hunter', cover)
    target = opponent(4., 4., hide_s=15.)
    pose = (3.3, 4., 0.)
    for elapsed in (66., 68., 70.):
        report.beep(elapsed, .5, pose, target)
        report.tick(elapsed + .5, pose, 0., 'SHOT_WAIT', target)
    assert all(shot['within_rule_range'] and not shot['line_of_sight'] for shot in report.beeps)
    assert report.result == 'evader_wins_three_misses'


def test_opponent_hunter_beeps_on_a_visible_evader():
    report = referee('evader')
    pose = (4., 4., 0.)
    report.tick(15., pose, 0., 'HIDE', None)
    target = opponent(3.3, 4., state='CHASE', first_discovery_s=65., sees_our_robot=True)
    report.tick(66., pose, 0., 'HIDE', target)
    report.tick(66.5, pose, 0., 'HIDE', target)
    assert report.beeps[0]['actor'] == 'opponent'
    assert report.result == 'hunter_wins_hit'


def test_stationary_rule_and_extraction_use_evader_pose_for_either_role():
    report = referee('evader')
    report.tick(15., (4., 4., 0.), 0., 'HIDE', None)
    report.tick(40., (4.01, 4., 0.), .2, 'FLEE', None)
    assert report.result == 'hunter_wins_rule_evader_moved_in_stationary_minute'
    assert report.stationary_minute_violation_at_s == 40.

    report = referee('hunter')
    report.tick(15., (0., 0., 0.), 0., 'START', opponent(4., 4., hide_s=15.))
    report.tick(60., (0., 0., 0.), 0., 'START', opponent(4., 4., hide_s=15.))
    report.tick(80., (1., 0., 0.), 0., 'SEARCH', opponent(.1, .1, state='FLEE'))
    assert report.result == 'evader_wins_extracted'
