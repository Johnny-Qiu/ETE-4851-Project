"""Summarize a Friday run from its saved trace and render an offline failure replay."""
import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path
import textwrap


ROOT = Path(__file__).resolve().parents[3]
FIELD_HALF_M = 15.24  # Events 3/4 field boundary in event_common.BOUND.
MAX_SAMPLE_GAP_S = 0.25
STUCK_AFTER_S = 5.0
STUCK_PROGRESS_M = 0.15
STUCK_TURN_RAD = 0.25
REVERSE_SPEED_MPS = -0.03
CLIP_FPS = 8


def contact_kind(alias):
    name = str(alias).rsplit('/', 1)[-1].lower()
    if name.startswith('scenariocover'):
        return 'block'
    if name.startswith('upost'):
        return 'post'
    return 'other'


def angle_between(a, b):
    return abs(math.remainder(a - b, math.tau))


def ordered(rows, key):
    return sorted((row for row in rows if row.get(key) is not None), key=lambda row: row[key])


def match_trace(trace):
    refs = ordered([row for row in trace.get('referee', []) if row.get('referee_start_s') is not None], 'elapsed_s')
    start = refs[0]['referee_start_s'] if refs else None
    end = trace.get('match_end_t')
    if end is None and refs:
        end = start + refs[-1]['elapsed_s']
    samples = [row for row in ordered(trace.get('samples', []), 't')
               if start is not None and start <= row['t'] <= end + 1e-6]
    return start, end, refs, samples


def contacts_in_match(trace, start, end, samples):
    if start is None:
        return None, [], 0
    rows = []
    for batch in trace.get('contacts', []):
        rows.extend(batch.get('samples') or [])
        rows.append(batch)
    contacts = ordered([dict(row, t=row.get('t', row.get('time'))) for row in rows], 't')
    sample_times = [row['t'] for row in samples]
    previous_count = 0
    match_steps = None
    unknown_steps = 0
    episodes = []
    recent = {}
    for row in contacts:
        tick = row['t']
        count = row.get('collision_steps')
        if count is None:
            continue
        collision_t = row.get('last_collision_time')
        if collision_t is None or collision_t < 0:
            collision_t = tick
        delta = count - previous_count
        previous_count = count
        if start <= tick <= end + MAX_SAMPLE_GAP_S and match_steps is None:
            match_steps = 0
        if delta <= 0 or not start <= collision_t <= end + 1e-6:
            continue
        match_steps = (match_steps or 0) + delta
        aliases = sorted(set(row.get('aliases') or []))
        if not aliases:
            unknown_steps += delta
            aliases = [None]
        elapsed = collision_t - start
        for alias in aliases:
            event = recent.get(alias)
            if event is not None and elapsed - event['end_s'] <= MAX_SAMPLE_GAP_S:
                event['end_s'] = elapsed
                continue
            before = bisect_right(sample_times, collision_t)
            last = samples[bisect_right(sample_times, collision_t - MAX_SAMPLE_GAP_S):before]
            reverse = any(pose['v'] < REVERSE_SPEED_MPS for pose in last) if last else None
            event = dict(alias=alias, kind=contact_kind(alias) if alias is not None else 'unknown',
                         start_s=elapsed, end_s=elapsed, reversing=reverse)
            episodes.append(event)
            recent[alias] = event
    return match_steps, episodes, unknown_steps


def stuck_intervals(trace, start, refs, samples):
    """Flag a continuous movement request without a 15 cm or 0.25 rad pose change."""
    commands = ordered(trace.get('commands', []), 't')
    command_times = [row['t'] for row in commands]
    ref_times = [row['elapsed_s'] for row in refs]
    stuck = []
    anchor = None
    previous_t = -math.inf
    for pose in samples:
        t = pose['t']
        cmd_at = bisect_right(command_times, t + 1e-6) - 1
        cmd = commands[cmd_at] if cmd_at >= 0 and t - command_times[cmd_at] <= MAX_SAMPLE_GAP_S else {}
        ref_at = bisect_right(ref_times, t - start + 1e-6) - 1
        core = {}
        if ref_at >= 0 and t - start - ref_times[ref_at] <= MAX_SAMPLE_GAP_S:
            core = refs[ref_at].get('core') or {}
        goal = core.get('goal')
        requested = abs(cmd.get('v', 0.0)) > 0.05 or abs(cmd.get('w', 0.0)) > 0.10
        if goal:
            requested |= (math.dist((pose['x'], pose['y']), goal[:2]) > STUCK_PROGRESS_M or
                          (len(goal) > 2 and angle_between(pose['yaw'], goal[2]) > STUCK_TURN_RAD))
        if anchor is not None:
            progressed = (math.dist((pose['x'], pose['y']), (anchor['x'], anchor['y'])) >= STUCK_PROGRESS_M or
                          angle_between(pose['yaw'], anchor['yaw']) >= STUCK_TURN_RAD)
            if not requested or progressed or t - previous_t > MAX_SAMPLE_GAP_S:
                if previous_t - anchor['t'] > STUCK_AFTER_S + 1e-6:
                    stuck.append(dict(start_s=anchor['t'] - start, end_s=previous_t - start,
                                      duration_s=previous_t - anchor['t']))
                anchor = None
        if anchor is None and requested:
            anchor = pose
        previous_t = t
    if anchor is not None and previous_t - anchor['t'] > STUCK_AFTER_S + 1e-6:
        stuck.append(dict(start_s=anchor['t'] - start, end_s=previous_t - start,
                          duration_s=previous_t - anchor['t']))
    return stuck


def encounter_evidence(role, final, trace, refs, start, end):
    """Read scripted sensor acquisition, our Hunter's pursuit and referee beeps."""
    opponent_rows = trace.get('opponent') or [row['opponent'] for row in refs if row.get('opponent')]
    opponent_rows = ordered([dict(row, t=row.get('time', row.get('t'))) for row in opponent_rows], 't')
    opponent = next((row for row in reversed(opponent_rows)
                     if start is not None and start <= row['t'] <= end + 1e-6), {})
    discovery = opponent.get('first_discovery_s', final.get('first_discovery_s'))
    in_match = [row for row in refs if start + row['elapsed_s'] <= end + 1e-6]
    engagement = next((row for row in in_match if (row.get('core') or {}).get('state') in ('INTERCEPT', 'SHOOT')), None)
    flight = next((row for row in in_match if (row.get('core') or {}).get('state') == 'FLEE'), None)
    hit = next((shot for shot in final.get('beeps', []) if shot.get('valid') and shot.get('completed')), None)
    flight_core = (flight.get('core') or {}) if flight else {}
    return dict(scripted_role='hunter' if role == 'evader' else 'evader',
                scripted_first_lidar_s=opponent.get('lidar_first_seen_s'),
                scripted_first_camera_s=opponent.get('camera_first_seen_s'),
                scripted_discovery_s=discovery, scripted_discovery_sensor=opponent.get('discovery_sensor'),
                our_hunter_lidar_engagement_s=engagement['elapsed_s'] if role == 'hunter' and engagement else None,
                our_evader_flee_s=flight['elapsed_s'] if role == 'evader' and flight else None,
                our_evader_flee_reason=flight_core.get('flee_reason') if role == 'evader' else None,
                our_evader_hunter_track=flight_core.get('hunter_seen') if role == 'evader' else None,
                tag_begin_s=hit['elapsed_s'] if hit else None,
                tag_s=hit['elapsed_s'] + hit['duration_s'] if hit else None,
                tag_actor=hit.get('actor') if hit else None, beeps=final.get('beeps', []))


def audit_run(result, trace):
    start, end, refs, samples = match_trace(trace)
    final = result.get('referee') or (refs[-1] if refs else {})
    elapsed = max(0.0, end - start) if start is not None else None
    role = result['scenario'].get('role')
    time_to_hide = final.get('time_to_hide_s')
    stationary = final.get('stationary_minute_violation')
    collision_steps, contacts, unknown_steps = contacts_in_match(trace, start, end, samples)
    # The batch may still contain a result emitted before contact samples were retained.
    if collision_steps is None and result.get('collision_steps'):
        unknown_steps = result['collision_steps']
    stuck = stuck_intervals(trace, start, refs, samples)
    oob_at = next((row['elapsed_s'] for row in refs if row.get('out_of_bounds')), None)
    stationary_row = next((row for row in refs if row.get('stationary_minute_violation')), {})
    stationary_at = stationary_row.get('stationary_minute_violation_at_s')
    if stationary_at is None:
        stationary_at = stationary_row.get('elapsed_s')
    failures = []

    def fail(kind, when, detail):
        failures.append(dict(kind=kind, elapsed_s=when, detail=detail))

    for episode in contacts:
        kind = episode['kind']
        if kind == 'unknown':
            continue
        when = episode['start_s']
        fail(kind + '_contact', when, f"CoppeliaSim detected contact with {episode['alias']}")
        if kind == 'block' and episode['reversing']:
            fail('reverse_into_cover', when, f"Reversed into {episode['alias']}")
    if unknown_steps:
        when = next((event['start_s'] for event in contacts if event['kind'] == 'unknown'), None)
        fail('unclassified_contact', when, f'{unknown_steps} collision steps without an alias')
    for interval in stuck:
        fail('stuck_over_5_s', interval['start_s'] + STUCK_AFTER_S,
             f"Movement requested with no pose progress for {interval['duration_s']:.2f} s")
    if final.get('out_of_bounds') or oob_at is not None:
        fail('out_of_bounds', oob_at, 'Referee recorded a field boundary crossing')
    if stationary and role == 'evader':
        fail('stationary_minute_violation', stationary_at, 'Referee recorded movement during the stationary minute')
    if result.get('error'):
        fail('runtime_error', elapsed, result['error'])
    elif not result.get('terminal_reached'):
        fail('no_terminal', elapsed, 'Match ended without a terminal state')
    elif not result.get('won') and not failures:
        fail('match_loss', elapsed, final.get('referee_result') or result.get('outcome') or 'No verified win')
    if result.get('timing_passed') is False:
        fail('timing', elapsed, 'Sensor rates or simulator real-time factor failed the timing gate')
    if result.get('delivery_passed') is False:
        fail('delivery', elapsed, 'Sensor delivery gaps failed the delivery gate')
    if result.get('success') and (collision_steps is None or len(samples) < 2 or final.get('out_of_bounds') is None
                                  or (role == 'evader' and stationary is None)):
        fail('missing_audit_telemetry', elapsed, 'The trace is missing pose, contact, or referee evidence')
    if not result.get('success') and not failures:
        fail('acceptance_gate', elapsed, 'Runner rejected the result despite a reported win')
    failures.sort(key=lambda row: (row['elapsed_s'] is None, row['elapsed_s'] or 0))

    unclassified = collision_steps is None or unknown_steps > 0
    measured_block_contacts = sum(e['kind'] == 'block' for e in contacts)
    measured_post_contacts = sum(e['kind'] == 'post' for e in contacts)
    block_reverse = [e['reversing'] for e in contacts if e['kind'] == 'block']
    encounter = encounter_evidence(role, final, trace, refs, start, end)
    return dict(referee_result=final.get('referee_result'), elapsed_s=elapsed,
                collision_steps=collision_steps, block_contacts=measured_block_contacts or (None if unclassified else 0),
                post_contacts=measured_post_contacts or (None if unclassified else 0),
                unclassified_collision_steps=unknown_steps, contact_episodes=contacts,
                reversing_into_cover=True if any(block_reverse) else None if unclassified or None in block_reverse else False,
                stuck_over_5_s=bool(stuck) if len(samples) > 1 else None, stuck_intervals=stuck,
                out_of_bounds=True if oob_at is not None else final.get('out_of_bounds'),
                stationary_minute_violation=stationary, time_to_hide_s=time_to_hide,
                evader_subject='our_robot' if role == 'evader' else 'scripted_opponent',
                truth_sample_count=len(samples), encounter=encounter, failures=failures)


def clip_intervals(failures, duration):
    intervals = []
    for finding in failures:
        focus = finding['elapsed_s'] if finding['elapsed_s'] is not None else duration
        focus = min(max(0.0, focus), duration)
        lo, hi = max(0.0, focus - 8.0), min(duration, focus + 2.0)
        if intervals and lo <= intervals[-1][1]:
            intervals[-1] = (intervals[-1][0], max(hi, intervals[-1][1]))
        else:
            intervals.append((lo, hi))
    return intervals


def render_failure_clip(path, result, trace, audit):
    """Render measured poses over fixture geometry, without subscribing to the simulator."""
    from PIL import Image, ImageDraw, ImageFont

    start, end, refs, samples = match_trace(trace)
    scenario = result['scenario']
    opponents = trace.get('opponent') or [row['opponent'] for row in refs if row.get('opponent')]
    opponents = ordered([dict(row, time=row.get('time', row.get('t'))) for row in opponents], 'time')
    opponent_times = [row['time'] for row in opponents]
    sample_times = [row['t'] for row in samples]
    ref_times = [row['elapsed_s'] for row in refs]
    duration = max(0.0, end - start) if samples else 0.0
    findings = list(audit['failures'])
    if result.get('terminal_reached') and not result.get('won'):
        encounter = audit['encounter']
        if encounter['scripted_discovery_s'] is not None:
            sensor = encounter['scripted_discovery_sensor']
            detail = f"Scripted {encounter['scripted_role']} discovery"
            if sensor:
                name = {'lidar': 'LiDAR', 'camera': 'camera', 'both': 'LiDAR and camera'}.get(sensor, sensor)
                detail += f' via {name}'
            findings.append(dict(kind='scripted_discovery', elapsed_s=encounter['scripted_discovery_s'], detail=detail))
        if encounter['our_hunter_lidar_engagement_s'] is not None:
            findings.append(dict(kind='hunter_engagement', elapsed_s=encounter['our_hunter_lidar_engagement_s'],
                                 detail='Our Hunter first acted on a LiDAR track'))
        if encounter['tag_s'] is not None:
            findings.append(dict(kind='tag', elapsed_s=encounter['tag_s'], detail='Valid referee beep completed'))
        if not any(row['kind'] == 'match_loss' for row in findings):
            findings.append(dict(kind='match_loss', elapsed_s=audit['elapsed_s'],
                                 detail=audit['referee_result'] or result.get('outcome') or 'No verified win'))
    findings.sort(key=lambda row: (row['elapsed_s'] is None, row['elapsed_s'] or 0))
    intervals = clip_intervals(findings, duration)
    times = [min(lo + i / CLIP_FPS, hi) for lo, hi in intervals
             for i in range(math.ceil((hi - lo) * CLIP_FPS) + 1)]
    finding_times = [row['elapsed_s'] if row['elapsed_s'] is not None else duration for row in findings]

    canvas = Image.new('RGB', (732, 478), '#101b25')
    draw = ImageDraw.Draw(canvas)
    normal = ImageFont.load_default(size=13)
    title = ImageFont.load_default(size=19)
    small = ImageFont.load_default(size=11)

    def point(x, y):
        return 227 + 13.5 * x, 245 - 13.5 * y

    def box(x, y, yaw, length, width):
        c, s = math.cos(yaw), math.sin(yaw)
        return [point(x + c * a - s * b, y + s * a + c * b)
                for a, b in ((length / 2, width / 2), (-length / 2, width / 2),
                             (-length / 2, -width / 2), (length / 2, -width / 2))]

    draw.rectangle((point(-FIELD_HALF_M, FIELD_HALF_M), point(FIELD_HALF_M, -FIELD_HALF_M)),
                   fill='#263b37', outline='#889c91', width=2)
    draw.line((point(-FIELD_HALF_M, 0), point(FIELD_HALF_M, 0)), fill='#5b7268')
    draw.line((point(0, -FIELD_HALF_M), point(0, FIELD_HALF_M)), fill='#5b7268')
    for cover in scenario.get('covers', []):
        draw.polygon(box(cover['x'], cover['y'], cover['yaw'], cover['length_m'], cover['width_m']),
                     fill='#88939b', outline='#b4bfc5')
    posts_path = ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json'
    for post in json.loads(posts_path.read_text(encoding='utf-8')):
        x, y = post['center']
        yaw = post['yaw']
        depth, width = post['depth_m'], post['width_m']
        pocket_depth, pocket_width = post['pocket_depth_m'], post['pocket_width_m']
        wall_width = (width - pocket_width) / 2
        for dx, dy, length, breadth in ((pocket_depth / 2, 0, depth - pocket_depth, width),
                                        (0, (width - wall_width) / 2, depth, wall_width),
                                        (0, -(width - wall_width) / 2, depth, wall_width)):
            draw.polygon(box(x + dx * math.cos(yaw) - dy * math.sin(yaw),
                             y + dx * math.sin(yaw) + dy * math.cos(yaw), yaw, length, breadth),
                         fill='#e3bb6e')
        draw.text((point(x, y)[0] + 7, point(x, y)[1] - 11), post['id'], font=small, fill='#e3bb6e')

    draw.text((20, 9), 'Event 3 failure replay', font=title, fill='#f0f4f8')
    draw.text((20, 460), 'Recorded CoppeliaSim poses. Map-frame view. Robot markers show heading.',
              font=small, fill='#b8c8d6')
    sidebar = 453
    for idx, label in enumerate(textwrap.wrap(scenario.get('name') or scenario.get('role') or 'Event 3', width=32)):
        draw.text((sidebar, 44 + idx * 17), label, font=normal, fill='#f0f4f8')
    draw.text((sidebar, 84), 'Our robot', font=normal, fill='#70ddff')
    draw.text((sidebar + 88, 84), 'Scripted opponent', font=normal, fill='#ffae79')
    draw.text((sidebar, 392), 'All findings are listed in result.json', font=small, fill='#b8c8d6')

    def robot(draw, row, color):
        x, y = point(row['x'], row['y'])
        yaw = row['yaw']
        draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill=color)
        draw.line((x, y, x + 13 * math.cos(yaw), y - 13 * math.sin(yaw)), fill=color, width=3)

    trail = [point(row['x'], row['y']) for row in samples]
    frames = []
    for elapsed in times:
        frame = canvas.copy()
        draw = ImageDraw.Draw(frame)
        index = min(range(len(findings)), key=lambda i: abs(finding_times[i] - elapsed))
        finding = findings[index]
        label = finding['kind'].replace('_', ' ')
        draw.text((sidebar, 199), label.capitalize(), font=title, fill='#ffbf94')
        for idx, detail in enumerate(textwrap.wrap(finding['detail'], width=34)[:9]):
            draw.text((sidebar, 230 + idx * 16), detail, font=normal, fill='#d9e4ec')
        simultaneous = [row['kind'].replace('_', ' ') for i, row in enumerate(findings)
                        if i != index and abs(finding_times[i] - finding_times[index]) < 0.1]
        for idx, line in enumerate(textwrap.wrap(', '.join(dict.fromkeys(simultaneous)), width=42)[:2]):
            draw.text((sidebar, 367 + idx * 12), line, font=small, fill='#ffbf94')
        if samples:
            stamp = start + elapsed
            ours = bisect_right(sample_times, stamp + 1e-6)
            if ours > 1:
                draw.line(trail[:ours], fill='#3b889e', width=2)
            if ours and stamp - sample_times[ours - 1] <= MAX_SAMPLE_GAP_S:
                robot(draw, samples[ours - 1], '#70ddff')
            opp = bisect_right(opponent_times, stamp + 1e-6)
            if opp and opponents[opp - 1].get('active', True) and stamp - opponent_times[opp - 1] <= MAX_SAMPLE_GAP_S:
                robot(draw, opponents[opp - 1], '#ffae79')
            ref = bisect_right(ref_times, elapsed + 1e-6) - 1
            state = (refs[ref].get('core') or {}).get('state') if ref >= 0 else None
            draw.text((sidebar, 120), f'Match time  {elapsed:6.2f} s', font=title, fill='#f0f4f8')
            if state:
                draw.text((sidebar, 152), state, font=normal, fill='#b8c8d6')
        else:
            draw.text((sidebar, 120), 'No recorded match poses', font=title, fill='#f0f4f8')
        frames.append(frame.convert('P', palette=Image.Palette.ADAPTIVE, colors=48))
    durations = [round(1000 / CLIP_FPS)] * len(frames)
    durations[-1] += 1600
    frames[0].save(path, format='GIF', save_all=True, append_images=frames[1:], duration=durations, loop=0,
                   comment=b'CoppeliaSim recorded-trace replay')
    return dict(path=path.name, source='recorded_trace' if samples else 'startup_diagnostic',
                intervals_s=intervals if samples else [], samples=len(samples))


def attach_evidence(output, result, trace):
    """Attach diagnostics to result before checkpointing, including a replay for any failure."""
    output = Path(output)
    audit = result['audit'] = audit_run(result, trace)
    audit['failure_clip'] = None
    if audit['failures']:
        result['success'] = False
        try:
            audit['clip'] = render_failure_clip(output / 'failure.gif', result, trace, audit)
            audit['failure_clip'] = audit['clip']['path']
        except (ImportError, OSError, ValueError) as exc:
            audit['clip_error'] = str(exc)
    return audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_dir', type=Path)
    args = parser.parse_args()
    result_path = args.run_dir / 'result.json'
    result = json.loads(result_path.read_text(encoding='utf-8'))
    trace = json.loads((args.run_dir / 'trace.json').read_text(encoding='utf-8'))
    attach_evidence(args.run_dir, result, trace)
    result_path.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
