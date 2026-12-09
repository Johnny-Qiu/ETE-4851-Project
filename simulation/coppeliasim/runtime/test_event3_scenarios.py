"""Regressions for the Friday field and independent scoring."""
import json
import math
import random
import sys

import pytest
from PIL import Image

from event3_scenarios import ROOT, check_controller_options, friday_scenario, write_friday_geofence_map

sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_navigation'))
from robot_navigation.friday_referee import FridayReferee


def opponent(x, y, *, state='HIDE', vx=0., vy=0., **fields):
    return dict(active=True, x=x, y=y, yaw=0., vx=vx, vy=vy, state=state, **fields)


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


@pytest.mark.parametrize('role', ('evader', 'hunter'))
def test_stationary_rule_uses_truth_displacement_from_first_hide_pose(role):
    report = referee(role)

    def tick(elapsed, x, speed, state='HIDE'):
        if role == 'evader':
            report.tick(elapsed, (x, 4., 0.), speed, state, None)
        else:
            hide_s = None if state == 'DEPLOY' else 15.
            report.tick(elapsed, (0., 0., 0.), 0., 'START', opponent(x, 4., state=state, vx=speed, hide_s=hide_s))

    tick(14., 4.1, .2, 'DEPLOY')
    tick(15., 4., .2)
    tick(16., 3.999, .2)
    assert report.result is None
    assert report.evader_speed_mps == .2
    assert report.evader_displacement_from_hide_m == pytest.approx(.001)

    tick(30., 3.99, .01)
    tick(35., 3.98, .01)
    assert report.result is None

    tick(40., 3.979, .01)
    assert report.result == 'hunter_wins_rule_evader_moved_in_stationary_minute'
    assert report.stationary_minute_violation_at_s == 40.
    assert report.evader_displacement_from_hide_m == pytest.approx(.021)


@pytest.mark.parametrize(('elapsed', 'discovery_s'), [(64., 64.), (75., None)])
def test_stationary_rule_allows_departure_on_discovery_or_at_minute_end(elapsed, discovery_s):
    report = referee('evader')
    report.tick(15., (4., 4., 0.), 0., 'HIDE', None)
    report.tick(60., (4., 4., 0.), 0., 'HIDE', opponent(0., 0., state='SEARCH'))
    report.tick(elapsed, (4.1, 4., 0.), .2, 'FLEE', opponent(0., 0., state='SEARCH', first_discovery_s=discovery_s))
    assert report.result is None
    assert report.stationary_minute_violation_at_s is None


def test_extraction_uses_scripted_evader_pose_when_our_robot_is_hunter():
    report = referee('hunter')
    report.tick(15., (0., 0., 0.), 0., 'START', opponent(4., 4., hide_s=15.))
    report.tick(60., (0., 0., 0.), 0., 'START', opponent(4., 4., hide_s=15.))
    report.tick(80., (1., 0., 0.), 0., 'SEARCH', opponent(.1, .1, state='FLEE'))
    assert report.result == 'evader_wins_extracted'


def test_strong_opponent_only_changes_the_scripted_hunter_speed_sensing_and_memory():
    for seed, height in ((1, .17), (4, .30)):
        typical = friday_scenario('evader', seed, height)
        strong = friday_scenario('evader', seed, height, 'strong')
        assert friday_scenario('evader', seed, height, 'typical') == typical
        assert strong['name'] == typical['name'] + '_strong'
        assert {k: v for k, v in strong.items() if k not in ('name', 'opponent')} == \
            {k: v for k, v in typical.items() if k not in ('name', 'opponent')}
        assert {k: v for k, v in strong['opponent'].items() if typical['opponent'].get(k) != v} == dict(
            speed_mps=1.35, sensing_fov_deg=180., memory_s=8., memory_lead_s=1.5)
    with pytest.raises(ValueError):
        friday_scenario('hunter', 1, .17, 'strong')
    with pytest.raises(ValueError):
        friday_scenario('evader', 1, .17, 'fast')


def test_batch_keeps_typical_run_names_and_marks_strong_runs(tmp_path):
    from event3_friday_batch import friday_cases, parse_args, run_case

    base = ['--sim-host', 'x', '--output', str(tmp_path), '--n', '1', '--controllers', 'mppi']
    args = parse_args(base + ['--evader-profiles', 'strong_short', 'strong_tall', '--opponents', 'typical', 'strong',
                              '--heights-cm', '17'])
    assert friday_cases(args) == [('mppi', role, profile, kind, 1, 17) for role, profile, kind in (
        ('hunter', 'default', 'typical'), ('evader', 'strong_short', 'typical'), ('evader', 'strong_short', 'strong'),
        ('evader', 'strong_tall', 'typical'), ('evader', 'strong_tall', 'strong'))]
    assert [c[3] for c in friday_cases(parse_args(base))] == ['typical'] * 6
    with pytest.raises(SystemExit):
        parse_args(base + ['--opponents', 'strong'])
    for kind, name in (('typical', 'mppi_evader_strong_short_seed01_opp17'),
                       ('strong', 'mppi_evader_strong_short_seed01_opp17_strong')):
        scenario = friday_scenario('evader', 1, .17, kind)
        (tmp_path / name).mkdir()
        (tmp_path / name / 'result.json').write_text(json.dumps(dict(
            scenario=scenario, controller='mppi', evader_profile='strong_short', success=True,
            audit=dict(failures=[]))))
        row = run_case(args, tmp_path, scenario, 'mppi', 'strong_short', 17, kind)
        assert (row['run'], row['opponent_kind']) == (name, kind)


def test_every_scripted_opponent_lidar_is_12_m():
    # match2d c8d7906: every LiDAR at 12 m (typical 6 -> 12, strong front 10 -> 12; 8 m stereo inside the 12 m cone).
    for role in ('evader', 'hunter'):
        assert friday_scenario(role, 3, .17)['opponent']['sensing_range_m'] == 12.
    assert friday_scenario('evader', 3, .30, 'strong')['opponent']['sensing_range_m'] == 12.


def test_simple_controller_allowed_for_trader_but_not_forward_only():
    check_controller_options('simple', False)   # Friday Event 4 Trader: simple follower + prestage 0.8
    check_controller_options('mppi', True)
    with pytest.raises(ValueError):
        check_controller_options('simple', True)
