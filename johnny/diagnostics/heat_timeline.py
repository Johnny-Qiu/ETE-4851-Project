#!/usr/bin/env python3
"""What the robot was doing and why, second by second, for one run (Events 3/4 game logs, Event 2 race logs).

    python johnny/diagnostics/heat_timeline.py <game_go_*.jsonl | race_*.csv> [--title "..."] > timeline.md

Reads the 10 Hz run log written by game_go.py / race_go.py and prints Markdown:
  1. a header (wall-clock GO, role, start pose, result, duration);
  2. an EVENT LIST: every decision change (state + the strategy's own reason), beeps/shots, safety stops (LiDAR
     reflex) on/off, stalls (throttle commanded but the wheels not turning for > 1 s), arm/disarm, map-pose jumps,
     the other robot first seen / lost, with wall clock (to match the videos), game time and where the car was;
  3. a 1 s table: wall clock, state, position, heading, speed, throttle, steering, LiDAR clear-ahead, goal.
Wall clock = the Pi clock (PST). Game time 0 = GO (the Hunter's clock starts at 60 s when GO was the 1:00 release).
"""
import argparse
import csv
import datetime as dt
import json
import math
from pathlib import Path


def hms(wall):
    return dt.datetime.fromtimestamp(wall).strftime('%H:%M:%S.%f')[:-5]


def role_of(states):
    s = set(states)
    if s & {'GO_TO_POST', 'DOCK', 'DOCK_WAIT_PERCEPTION', 'BLIND_DOCK', 'STAGE_STOP', 'UNDOCK', 'EXIT', 'NEAR_BEEP'}:
        return 'Event 4 Trader'
    if s & {'SCAN', 'DEPLOY', 'HIDE', 'FLEE', 'DEPLOY_SETTLE', 'DODGE'}:
        return 'Event 3 Evader'
    if s & {'SEARCH', 'INTERCEPT', 'REACQUIRE', 'SHOOT', 'SHOT_WAIT', 'GUARD', 'START'}:
        return 'Event 3 Hunter'
    return 'Event 3/4'


MEANING = {
    'START': 'Hunter: holding still until its release time', 'SEARCH': 'Hunter: searching (spiral / unseen areas)',
    'INTERCEPT': 'Hunter: driving to cut off / reach a target track', 'REACQUIRE': 'Hunter: target lost, heading to where it was last seen',
    'SHOOT': 'Hunter: firing a shot (beep)', 'SHOT_WAIT': 'Hunter: holding still through the shot beep', 'GUARD': 'Hunter: circling the centre',
    'SCAN': 'Evader: looking at the start', 'DEPLOY': 'Evader: driving to its hiding spot', 'DEPLOY_SETTLE': 'Evader: at the hide, settling',
    'HIDE': 'Evader: parked, hiding', 'FLEE': 'Evader: running for the diagonal safe zone', 'DODGE': 'Evader: dodging inside its quadrant',
    'GO_TO_POST': 'Trader: driving to the next post', 'STAGE_STOP': 'Trader: stopped at the line-up point', 'DOCK': 'Trader: creeping into the pocket',
    'DOCK_WAIT_PERCEPTION': 'Trader: waiting for the LiDAR post fit', 'BLIND_DOCK': 'Trader: straight-in dock without a post fit',
    'BLIND_ABORT': 'Trader: blind dock found no back wall, backing out', 'BEEP': 'Trader: beeping (trade / near beep)',
    'UNDOCK': 'Trader: backing out of the post', 'DEPART_TURN': 'Trader: turning away from the post', 'REORDER': 'Trader: changed post order',
    'WAIT_POST': 'Trader: waiting for a busy post', 'YIELD': 'Trader: yielding to a robot', 'EXIT': 'Trader: leaving the field',
    'PERCEPTION_TIMEOUT': 'Trader: no post fit in time', 'DONE': 'finished',
}


def game_timeline(path, title):
    rows = [json.loads(l) for l in open(path, encoding='utf-8') if l.strip().startswith('{')]
    rows = [r for r in rows if r.get('game')]
    if not rows:
        return '(empty log)\n'
    states = [r['game'].get('state') for r in rows]
    role = role_of(states)
    g0 = rows[0]['game']; wall0 = rows[0]['wall'] - rows[0]['t']
    clock0 = (g0.get('elapsed_s') or rows[0]['t']) - rows[0]['t']   # game time at GO (60 = Hunter GO at 1:00)
    out = [f'# {title or Path(path).stem}: {role}\n',
           f'- **GO (wall clock):** {hms(wall0)}   **game clock at GO:** {clock0:.0f} s   **duration:** {rows[-1]["t"]:.1f} s',
           f'- **Start pose (map):** ({rows[0]["pose"][0]:+.2f}, {rows[0]["pose"][1]:+.2f}) m, heading {math.degrees(rows[0]["pose"][2]):+.0f} deg',
           f'- **Ended:** {states[-1]} {rows[-1]["game"].get("result") or ""}'.rstrip(),
           f'- Log: `{path}`\n', '## Events\n', '| Wall clock | Game s | Event | Where (x, y, heading) | Speed |', '|---|---|---|---|---|']
    ev = []

    def add(r, text):
        p = r.get('pose') or [0, 0, 0]; d = r.get('drive') or {}
        ev.append(f'| {hms(r["wall"])} | {r["t"] + clock0:6.1f} | {text} | ({p[0]:+.2f}, {p[1]:+.2f}, {math.degrees(p[2]):+.0f}) | {d.get("v", 0) or 0:+.2f} |')

    prev_state = prev_res = prev_flee = None; prev_safety = prev_armed = False; stall_since = None; stalled = False
    prev_pose = None; seen = False; last_seen_t = -9; shots = 0; visited = []
    for r in rows:
        g = r['game']; d = r.get('drive') or {}; p = r.get('pose') or [0, 0, 0]
        st, res, flee = g.get('state'), g.get('result') or '', g.get('flee_reason')
        if st != prev_state:
            add(r, f'**{st}**: {MEANING.get(st, "")}' + (f' (goal {tuple(round(v, 2) for v in g["goal"][:2])})' if g.get('goal') else ''))
        if res and res != prev_res:
            add(r, f'reason/result: *{res}*')
        if flee and flee != prev_flee:
            add(r, f'flee reason: *{flee}*')
        for b in r.get('beeps') or []:
            add(r, '**BEEP** ' + str(b.get('msg', ''))[:60])
        if (g.get('shots') or 0) > shots:
            shots = g['shots']; add(r, f'**SHOT {shots}**')
        if (g.get('visited') or []) != visited:
            visited = g.get('visited') or []; add(r, f'**post counted**: visited {visited}')
        armed = d.get('state') == 'armed'
        if armed != prev_armed:
            add(r, ('ARMED' if armed else 'DISARMED') + (f' ({d.get("reason")})' if not armed and d.get('reason') else ''))
        sfs = bool(d.get('safety_stop'))
        if sfs != prev_safety:
            add(r, f'**LiDAR safety stop {"ON" if sfs else "off"}**' + (f' (clear ahead {d.get("clear_ahead")} m)' if sfs else ''))
        thr, v = abs(d.get('throttle') or 0), abs(d.get('v') or 0)
        if thr > .05 and v < .03:
            stall_since = stall_since if stall_since is not None else r['t']
            if not stalled and r['t'] - stall_since > 1.:
                stalled = True; add(r, f'**STALL**: throttle {thr:.2f}, steering {d.get("steering")}, wheels not turning')
        else:
            if stalled:
                add(r, 'stall over: moving again')
            stall_since, stalled = None, False
        if prev_pose is not None:
            jump = math.hypot(p[0] - prev_pose[0], p[1] - prev_pose[1]); turn = abs(math.degrees(math.atan2(math.sin(p[2] - prev_pose[2]), math.cos(p[2] - prev_pose[2]))))
            if jump > .5 or turn > 25:
                add(r, f'map pose JUMP {jump:.2f} m / {turn:.0f} deg in one step (localization correction)')
        hs = g.get('hunter_seen')
        if hs and not seen:
            seen = True; add(r, f'other robot (Hunter) first seen at ({hs[1]:+.1f}, {hs[2]:+.1f}), {math.hypot(hs[1] - p[0], hs[2] - p[1]):.1f} m away')
        if hs:
            last_seen_t = r['t']
        elif seen and r['t'] - last_seen_t > 3:
            seen = False; add(r, 'other robot no longer seen (3 s)')
        prev_state, prev_res, prev_flee, prev_safety, prev_armed, prev_pose = st, res or prev_res, flee or prev_flee, sfs, armed, p
    out += ev
    out += ['\n## Every second\n', '| Wall clock | Game s | State | x, y (m) | Heading | Speed | Throttle | Steer | Clear ahead | Goal |',
            '|---|---|---|---|---|---|---|---|---|---|']
    nxt = 0.
    for r in rows:
        if r['t'] + 1e-6 < nxt:
            continue
        nxt = math.floor(r['t']) + 1
        g = r['game']; d = r.get('drive') or {}; p = r.get('pose') or [0, 0, 0]
        goal = tuple(round(v, 1) for v in g['goal'][:2]) if g.get('goal') else ''
        out.append(f'| {hms(r["wall"])} | {r["t"] + clock0:5.0f} | {g.get("state")} | {p[0]:+.1f}, {p[1]:+.1f} | {math.degrees(p[2]):+.0f} | '
                   f'{d.get("v", 0) or 0:+.2f} | {d.get("throttle", 0) or 0:+.2f} | {d.get("steering", 0) or 0:+.2f} | {d.get("clear_ahead")} | {goal} |')
    return '\n'.join(out) + '\n'


def race_timeline(path, title):
    rows = list(csv.DictReader(open(path)))
    summ = Path(path).with_suffix('.json')
    s = json.load(open(summ)) if summ.exists() else {}
    stamp = Path(path).stem.split('_', 1)[1]
    go = dt.datetime.strptime(stamp, '%Y%m%d_%H%M%S')
    f = lambda r, k: float(r[k]) if r.get(k) not in (None, '') else float('nan')   # noqa: E731
    out = [f'# {title or Path(path).stem}: Event 2 race\n', f'- **GO (wall clock, file stamp):** {go:%H:%M:%S}   **result:** {s.get("result", rows[-1]["race_state"])}'
           + (f' {s["finish_s"]:.1f} s' if s.get('finish_s') else ''), f'- Log: `{path}`\n', '## Events\n',
           '| Wall clock | Race s | Event | Odometry s (m) | Speed |', '|---|---|---|---|---|']
    prev = None; blind = None
    for r in rows:
        t = f(r, 't'); w = (go + dt.timedelta(seconds=t)).strftime('%H:%M:%S.%f')[:-5]
        if r['race_state'] != prev:
            out.append(f'| {w} | {t:5.1f} | **{r["race_state"]}**: {r["race_reason"]} | {f(r, "odom_s_m"):.2f} | {f(r, "v"):+.2f} |'); prev = r['race_state']
        cams = (f(r, 'f_conf') or 0) > 0 or (f(r, 'r_conf') or 0) > 0
        if not cams and blind is None:
            blind = t
        if cams and blind is not None:
            if t - blind > 1.:
                out.append(f'| {w} | {t:5.1f} | no camera saw the lane for {t - blind:.1f} s (steering on wheels + IMU) | {f(r, "odom_s_m"):.2f} | {f(r, "v"):+.2f} |')
            blind = None
    out += ['\n## Every second\n', '| Wall clock | Race s | State | Odometry s | Speed | Steer | Front lane conf / offset | Rear conf / offset | Lane y | Heading (IMU) |',
            '|---|---|---|---|---|---|---|---|---|---|']
    nxt = 0.
    for r in rows:
        t = f(r, 't')
        if t + 1e-6 < nxt:
            continue
        nxt = math.floor(t) + 1
        w = (go + dt.timedelta(seconds=t)).strftime('%H:%M:%S')
        out.append(f'| {w} | {t:4.0f} | {r["race_state"]} | {f(r, "odom_s_m"):.2f} | {f(r, "v"):+.2f} | {f(r, "steering"):+.2f} | '
                   f'{r["f_conf"]} / {r["f_off"]} | {r["r_conf"]} / {r["r_off"]} | {r["lane_y"]} | {r["yaw"]} |')
    return '\n'.join(out) + '\n'


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('log'); ap.add_argument('--title', default='')
    a = ap.parse_args()
    print(race_timeline(a.log, a.title) if a.log.endswith('.csv') else game_timeline(a.log, a.title), end='')
