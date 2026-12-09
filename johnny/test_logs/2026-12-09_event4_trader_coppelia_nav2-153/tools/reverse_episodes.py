"""Break post-departure fast reversing (v<-0.03) into episodes and explain each one.

Usage (in AGV-Lyrical, sourced): python3 reverse_episodes.py <seed_run_dir>
"""
import json, math, sys
from pathlib import Path

REPO = Path('/mnt/c/Users/jpgre/ETE-4851-Project')
sys.path.insert(0, str(REPO / 'ros2_ws/src/robot_navigation'))
from robot_navigation.simulation_fixtures import undock_travel  # noqa: E402

run = Path(sys.argv[1])
trace = json.loads((run / 'trace.json').read_text())
result = json.loads((run / 'result.json').read_text())
samples = trace['samples']
ref = trace['referee'][-1]
start = ref['referee_start_s']
beeps = ref.get('beeps', [])
policy = result['departure_policy']
posts = json.loads((REPO / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())
geometry = dict(policy, posts=posts)
posts_by_id = {p['id']: p for p in posts}
checks = undock_travel(samples, beeps, start, limit_m=policy['reverse_limit_m'],
                       minimum_turn_rad=policy['minimum_audited_turn_rad'], departure_geometry=geometry)
print('referee_start_s', start, ' zone', round(policy['staging_reverse_zone_m'], 3))
print('REPRODUCED max-distance per leg:',
      [(c['post'], None if c['additional_route_reverse_max_target_distance_m'] is None
        else round(c['additional_route_reverse_max_target_distance_m'], 3)) for c in checks])
print('STORED                         :',
      [(c['post'], None if c['additional_route_reverse_max_target_distance_m'] is None
        else round(c['additional_route_reverse_max_target_distance_m'], 3)) for c in result['undock_checks']])

transitions = result['transitions']


def state_at(elapsed):
    s = None
    for tr in transitions:
        if tr['elapsed_s'] <= elapsed + 1e-6:
            s = (tr['state'], tr.get('result'))
    return s


def plan_at(t):
    best = None
    for p in trace['plans']:
        if p['t'] <= t:
            best = p
    return best


def plan_reverse_segments(plan):
    """Length of plan segments whose motion is against the pose heading (Nav2 reverse)."""
    if not plan:
        return None, None
    rev = 0.
    total = 0.
    for a, b in zip(plan['poses'], plan['poses'][1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        d = math.hypot(dx, dy)
        total += d
        if dx * math.cos(a[2]) + dy * math.sin(a[2]) < -1e-4:
            rev += d
    return rev, total


def nav_vx(t0, t1):
    vals = [c['vx'] for c in trace['nav_commands'] if t0 <= c['t'] <= t1]
    return (min(vals), max(vals), len(vals)) if vals else None


for c in checks:
    target = c['route_target_xy']
    if target is None or c['departure_verified_at_s'] is None:
        continue
    t_done = c['departure_verified_at_s']
    nxt = [b for b in beeps if b.get('role') == 'trader' and b.get('valid') and b.get('completed')]
    idx = [b['post'] for b in nxt].index(c['post'])
    t_end = start + nxt[idx + 1]['elapsed_s'] if idx + 1 < len(nxt) else math.inf
    episodes = []
    cur = None
    for a, b in zip(samples, samples[1:]):
        if b['t'] <= t_done or b['t'] >= t_end:
            continue
        dx, dy = b['x'] - a['x'], b['y'] - a['y']
        heading = a['yaw'] + math.remainder(b['yaw'] - a['yaw'], 2 * math.pi) / 2
        lon = dx * math.cos(heading) + dy * math.sin(heading)
        fast = lon < -1e-5 and b.get('v', 0.) < -.03
        if fast:
            gap = math.hypot(b['x'] - target[0], b['y'] - target[1])
            if cur is None or b['t'] - cur['t1'] > 0.25:
                cur = dict(t0=b['t'], t1=b['t'], dist=0., gaps=[], vmin=0., x0=(b['x'], b['y']))
                episodes.append(cur)
            cur['t1'] = b['t']
            cur['dist'] += math.hypot(dx, dy)
            cur['gaps'].append(gap)
            cur['vmin'] = min(cur['vmin'], b['v'])
    print(f"\n=== leg after {c['post']} -> target staging {tuple(round(v, 2) for v in target)}; "
          f"departure done t={t_done:.2f}; next beep t={t_end:.2f}")
    for e in episodes:
        el0 = e['t0'] - start
        pl = plan_at(e['t0'])
        rev, tot = plan_reverse_segments(pl)
        print(f"  reverse t={e['t0']:.2f}-{e['t1']:.2f} (elapsed {el0:.1f}s, {e['t0'] - t_done:.1f}s after departure) "
              f"len={e['dist']:.3f} m vmin={e['vmin']:.2f} gap {e['gaps'][0]:.2f}->{e['gaps'][-1]:.2f} (max {max(e['gaps']):.2f}) "
              f"state={state_at(el0)} navvx={nav_vx(e['t0'] - .3, e['t1'])} "
              f"plan@{pl['t'] if pl else None}: reverse {rev and round(rev, 2)} of {tot and round(tot, 2)} m")
        # Where is the car relative to the Nav2 goal (plan end = prestage waypoint) and the staging yaw?
        if idx + 1 >= len(nxt):  # last leg: target is the exit, no staging yaw
            print('     (exit leg: no staging yaw to compare)')
            continue
        post_id = nxt[idx + 1]['post']
        staging_yaw = posts_by_id[post_id]['staging'][2]
        goal = pl['poses'][-1] if pl else None
        for when, t in (('before', e['t0'] - 1.0), ('start', e['t0']), ('end', e['t1'])):
            s = min(samples, key=lambda q: abs(q['t'] - t))
            dg = math.hypot(s['x'] - goal[0], s['y'] - goal[1]) if goal else None
            print(f"     {when:6s} t={s['t']:.2f} v={s['v']:+.2f} w={s['w']:+.2f} dist_to_goal={dg:.2f} "
                  f"goal_yaw_err={math.degrees(abs(math.remainder(s['yaw'] - goal[2], 2 * math.pi))):.0f}deg "
                  f"staging_yaw_err={math.degrees(abs(math.remainder(s['yaw'] - staging_yaw, 2 * math.pi))):.0f}deg")
        el1 = e['t1'] - start
        after = [tr for tr in transitions if el0 - 3 <= tr['elapsed_s'] <= el1 + 8]
        print('     transitions:', [(round(tr['elapsed_s'], 2), tr['state'], tr.get('result')) for tr in after])
