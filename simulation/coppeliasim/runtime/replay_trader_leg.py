"""Replay a completed inter-post leg from its uninterrupted ROS match recording."""
import argparse
import gzip
import json
import math
from pathlib import Path

from robot_navigation.simulation_fixtures import docking_restarts, undock_travel


def planned_reverse(poses):
    reverse = 0.0
    for a, b in zip(poses, poses[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        heading = a[2] + math.remainder(b[2] - a[2], 2 * math.pi) / 2
        if dx * math.cos(heading) + dy * math.sin(heading) < -1e-5:
            reverse += math.hypot(dx, dy)
    return reverse


def replay(directory, target, posts):
    result = json.loads((directory / 'result.json').read_text())
    plain = directory / 'trace.json'
    if plain.exists():
        trace = json.loads(plain.read_text())
    else:  # bundle from export_trader_leg.py
        with gzip.open(directory / 'trace.json.gz', 'rt') as handle:
            trace = json.load(handle)
    referee = result['referee']
    epoch = referee['referee_start_s']
    trades = [b for b in referee['beeps'] if b.get('completed') and b.get('valid')]
    index = next(i for i, trade in enumerate(trades) if trade['post'] == target)
    if index == 0:
        raise ValueError('An inter-post leg needs a previous credited trade')
    previous, arrival = trades[index - 1], trades[index]
    states = [s for s in result['transitions']
              if previous['elapsed_s'] < s['elapsed_s'] < arrival['elapsed_s']]
    begin = next(s['elapsed_s'] for s in states if s['state'] == 'GO_TO_POST')
    capture = next(s['elapsed_s'] for s in states
                   if s['elapsed_s'] > begin and s['state'] in ('STAGE_STOP', 'DOCK'))
    end = arrival['elapsed_s']
    plans = [p for p in trace['plans'] if begin - 1e-6 <= p['t'] - epoch <= capture and p['poses']]
    commands = [c['vx'] for c in trace['nav_commands'] if begin <= c['t'] - epoch <= capture]
    if not plans or not commands:
        raise ValueError('Recorded approach lacks Nav2 plans or commands')
    goal = next(p['staging'] for p in posts if p['id'] == target)
    entry = next(s for s in trace['samples'] if begin <= s['t'] - epoch <= capture
                 and math.hypot(s['x'] - goal[0], s['y'] - goal[1]) <= 4.0)
    plan = next(p for p in reversed(plans) if p['t'] <= entry['t'])
    policy = result['departure_policy']
    audits = undock_travel(trace['samples'], referee['beeps'], epoch, policy['reverse_limit_m'],
                           policy['minimum_audited_turn_rad'], dict(policy, posts=posts))
    audit = next(row for row in audits if row['post'] == previous['post'])
    if audit != next(row for row in result['undock_checks'] if row['post'] == previous['post']):
        raise ValueError('Physical route audit differs from the recorded full match')
    return {
        'scenario': result['scenario']['name'], 'previous_post': previous['post'], 'target': target,
        'route_start_s': begin, 'first_capture_s': capture, 'trade_s': end,
        'entry_within_4m': {key: entry[key] for key in ('x', 'y', 'yaw', 'v', 'w')},
        'entry_elapsed_s': entry['t'] - epoch, 'entry_plan_elapsed_s': plan['t'] - epoch,
        'entry_plan_reverse_m': planned_reverse(plan['poses']),
        'plans_to_capture': len(plans), 'nav_commands_to_capture': len(commands),
        'reverse_command_runs': sum(v < -.03 and (i == 0 or commands[i - 1] >= -.03)
                                    for i, v in enumerate(commands)),
        'docking_restarts': docking_restarts(s['state'] for s in states if s['elapsed_s'] >= begin),
        'route_reverse_m': audit['additional_route_reverse_m'],
        'route_reverse_max_staging_distance_m': audit['additional_route_reverse_max_target_distance_m'],
        'route_limit_m': policy['route_reverse_limit_m'], 'full_match_passed': result['success'],
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--post', default='post_4')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    posts_file = root / 'ros2_ws/src/robot_navigation/config/event_posts.json'
    print(json.dumps(replay(args.run, args.post, json.loads(posts_file.read_text())), indent=2))

