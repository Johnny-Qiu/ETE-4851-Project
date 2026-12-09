#!/usr/bin/env python3
"""One-page report of a real-car event run (J29 Evader, J30 Hunter, J38 Event 4 dock), with PASS/FAIL.

Reads what the car saves on its own (no ROS needed, runs on the Pi or a laptop):
  ~/logs/game_go_<date_time>.jsonl   game_go.py --go run log, 10 Hz (game / goal_follower / drive status, pose, beeps)
  ~/logs/event_event3.log            dashboard event log (launch output + game_go prints; last session is used)
  ~/test_logs/goal_follower_*.csv    optional: 20 Hz follower ticks (only for the follower's own peak speed)

    python3 johnny/diagnostics/event_run_report.py                      # newest run log + event log, test from role
    python3 johnny/diagnostics/event_run_report.py --test J38 --event-log ~/logs/event_trader.log
    python3 johnny/diagnostics/event_run_report.py --run-log ~/logs/game_go_20261209_101500.jsonl --out report.txt

Criteria are the TASKS.md rows (2026-12-09): see evaluate_j29 / evaluate_j30 / evaluate_j38. Times are seconds since
GO. "clear" = base_node drive/status clear_ahead: LiDAR free distance ahead of the front bumper (0.17 m from
base_link, the CAD footprint), so at a U-post it is the back-wall distance the Trader's 0.03-0.07 m beep rule uses.
"""
import argparse
import glob
import json
import math
import os
import re
import statistics
import sys

STILL_MPS = 0.05
ROLE_TEST = {'evader': 'J29', 'hunter': 'J30', 'trader': 'J38'}


# ---------------------------------------------------------------- loading
def load_run_log(path):
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line:
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    pass          # a line cut by Ctrl+C / power loss
    return rows


def last_session(text):
    """The last '==== <date> start {settings}' block of an event log: (settings dict, lines)."""
    lines = text.splitlines()
    start = max((i for i, l in enumerate(lines) if l.startswith('==== ') and ' start ' in l), default=None)
    if start is None:
        return {}, lines
    settings = {}
    m = re.search(r' start (\{.*\})\s*$', lines[start])
    if m:
        try:
            settings = json.loads(m.group(1))
        except ValueError:
            pass
    return settings, lines[start + 1:]


def newest(pattern):
    files = sorted(glob.glob(os.path.expanduser(pattern)), key=os.path.getmtime)
    return files[-1] if files else None


# ---------------------------------------------------------------- per-tick helpers
def g(row, *keys, default=None):
    v = row
    for k in keys:
        if not isinstance(v, dict):
            return default
        v = v.get(k)
    return default if v is None else v


def speed(row):
    v = g(row, 'drive', 'v')
    return float(v) if isinstance(v, (int, float)) else None


def state(row):
    return g(row, 'game', 'state', default='-')


def segments(rows, key):
    """[(t_start, t_end, value)] runs of equal key(row)."""
    out = []
    for r in rows:
        v = key(r)
        if out and out[-1][2] == v:
            out[-1][1] = r['t']
        else:
            if out:
                out[-1][1] = r['t']
            out.append([r['t'], r['t'], v])
    return [tuple(s) for s in out]


def state_timeline(rows):
    return segments(rows, state)


def speed_per_state(rows):
    """{state: (time in state s, peak |v|, median |v| while moving, samples)} in first-seen order."""
    acc = {}
    for (t0, t1, st) in state_timeline(rows):
        acc.setdefault(st, [0., []])[0] += t1 - t0
    for r in rows:
        v = speed(r)
        if v is not None:
            acc.setdefault(state(r), [0., []])[1].append(abs(v))
    out = {}
    for st, (dur, vs) in acc.items():
        moving = [v for v in vs if v > STILL_MPS]
        out[st] = (dur, max(vs) if vs else None, statistics.median(moving) if moving else 0., len(vs))
    return out


def safety_stops(rows):
    """[(t_start, duration, min clear_ahead, game state at start)] while drive/status safety_stop is set."""
    out = []
    for t0, t1, on in segments(rows, lambda r: bool(g(r, 'drive', 'safety_stop'))):
        if on:
            seg = [r for r in rows if t0 <= r['t'] <= t1 and g(r, 'drive', 'safety_stop')]
            clears = [g(r, 'drive', 'clear_ahead') for r in seg if g(r, 'drive', 'clear_ahead') is not None]
            out.append((t0, t1 - t0, min(clears) if clears else None, state(seg[0])))
    return out


def no_progress_aborts(rows, lines):
    """(times from the run log, count of 'ABORTED: no progress' lines in the event log)."""
    times, prev = [], None
    for r in rows:
        fs = str(g(r, 'follower', 'state', default=''))
        if fs.startswith('ABORTED: no progress') and fs != prev:
            times.append(r['t'])
        prev = fs
    n_log = sum(1 for l in lines if 'ABORTED: no progress' in l)
    return times, n_log


def at(rows, t):
    """Run-log row nearest to time t."""
    return min(rows, key=lambda r: abs(r['t'] - t)) if rows else None


def beeps(rows):
    """[(t, clear_ahead, game state, pose)] for each /simulation/beep message in the run log."""
    if not rows:
        return []
    offset = rows[0]['wall'] - rows[0]['t']
    out = []
    for r in rows:
        for b in r.get('beeps') or []:
            t = b['wall'] - offset
            # the beep is published on entering BEEP / SHOOT; the clear reading is the tick's (<= 0.1 s old)
            out.append((round(t, 2), g(r, 'drive', 'clear_ahead'), state(r), r.get('pose')))
    return out


def shots(rows):
    return max((g(r, 'game', 'shots', default=0) for r in rows), default=0)


def path_length(rows):
    pts = [r['pose'] for r in rows if r.get('pose')]
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(pts, pts[1:]))


def yaw_swept(rows):
    ys = [r['pose'][2] for r in rows if r.get('pose')]
    return sum(abs(math.remainder(b - a, 2 * math.pi)) for a, b in zip(ys, ys[1:]))


def in_states(rows, names):
    return [r for r in rows if any(state(r) == n or state(r).startswith(n + '_') for n in names)]


# ---------------------------------------------------------------- event-log facts
def ready(lines):
    ok = any('READY after' in l for l in lines)
    fails = [l.strip() for l in lines if re.match(r'^\s*FAIL\s', l)]
    return ok and not any('NOT READY' in l for l in lines), fails


def disarmed(lines):
    return any(re.search(r'disarm: \(True', l) for l in lines)


def evader_hide(lines):
    for l in lines:
        m = re.search(r'Evader hide \(([-\d.]+), ([-\d.]+)\) m', l)
        if m:
            return float(m.group(1)), float(m.group(2))
    return None


def creep_on(lines):
    for l in lines:
        m = re.search(r'safety True \(creep ([\d.]+) m/s\)', l)
        if m:
            return float(m.group(1))
    return None


# ---------------------------------------------------------------- criteria (TASKS.md J29 / J30 / J38)
def verdict(ok):
    return 'PASS' if ok else 'FAIL'


def log_check(lines, name, ok, detail):
    """A criterion read from the event log: n/a (not FAIL) when there is no event log at all."""
    return (name, verdict(ok) if lines else 'n/a', detail if lines else 'no event log')


def evaluate_common(rows, lines):
    r_ok, fails = ready(lines)
    detail = 'READY seen' if r_ok else ('; '.join(fails[:3]) or 'no READY line')
    return [log_check(lines, 'READY, no FAIL lines', r_ok, detail)]


def evaluate_j29(rows, lines):
    out = evaluate_common(rows, lines)
    scan = in_states(rows, ['SCAN'])
    swept = yaw_swept(scan)
    out.append(('Scan turn (SCAN, >= 150 deg)', verdict(bool(scan) and swept >= math.radians(150)),
                f'{math.degrees(swept):.0f} deg in {len(scan) / 10:.1f} s' if scan else 'no SCAN state'))
    hide = evader_hide(lines)
    r = math.hypot(*hide) if hide else None
    out.append(('Hide logged 11-13 m out', verdict(hide is not None and 11. <= r <= 13.),
                f'hide ({hide[0]:.2f}, {hide[1]:.2f}), {r:.2f} m' if hide else 'no "Evader hide" line'))
    deploy = in_states(rows, ['DEPLOY', 'SCAN'])
    hide_rows = in_states(rows, ['HIDE'])
    if hide and deploy and hide_rows and deploy[0].get('pose'):
        direct = math.dist(deploy[0]['pose'][:2], hide)
        length = path_length(deploy)
        out.append(('Drives there without wandering (path <= 1.4 x direct + 1 m)',
                    verdict(length <= 1.4 * direct + 1.), f'path {length:.1f} m, direct {direct:.1f} m'))
    else:
        out.append(('Drives there without wandering (path <= 1.4 x direct + 1 m)', 'FAIL',
                    'never reached HIDE' if not hide_rows else 'no pose / hide'))
    if hide_rows:
        settled = [r for r in hide_rows if r['t'] >= hide_rows[0]['t'] + 2.]
        park = (settled or hide_rows)[0].get('pose')
        err = math.dist(park[:2], hide) if park and hide else None
        out.append(('Parks at the hide (< 0.5 m)', verdict(err is not None and err < .5),
                    f'{err:.2f} m from the logged hide at {hide_rows[0]["t"]:.1f} s' if err is not None else 'no pose'))
        vmax = max((abs(speed(r)) for r in settled if speed(r) is not None), default=0.)
        poses = [r['pose'] for r in settled if r.get('pose')]
        drift = max((math.dist(p[:2], poses[0][:2]) for p in poses), default=0.)
        out.append(('Parks still in HIDE (|v| <= 0.05 m/s, drift <= 0.10 m)', verdict(vmax <= STILL_MPS and drift <= .10),
                    f'max |v| {vmax:.2f} m/s, drift {drift:.2f} m over {len(settled) / 10:.0f} s'))
    else:
        out.append(('Parks at the hide (< 0.5 m)', 'FAIL', 'never reached HIDE'))
        out.append(('Parks still in HIDE (|v| <= 0.05 m/s, drift <= 0.10 m)', 'FAIL', 'never reached HIDE'))
    out.append(log_check(lines, 'Stop disarms', disarmed(lines), 'disarm acknowledged' if disarmed(lines) else 'no "disarm: (True" line'))
    return out


def evaluate_j30(rows, lines):
    out = evaluate_common(rows, lines)
    minute = [abs(speed(r)) for r in rows if r['t'] < 58. and speed(r) is not None]
    out.append(('Still for the deployment minute (|v| <= 0.05 m/s to 58 s)',
                verdict(bool(minute) and max(minute) <= STILL_MPS), f'max |v| {max(minute):.2f} m/s' if minute else 'no data'))
    after = [abs(speed(r)) for r in rows if r['t'] >= 60. and speed(r) is not None]
    out.append(('Moves out after 60 s (|v| >= 0.3 m/s)', verdict(bool(after) and max(after) >= .3),
                f'max |v| {max(after):.2f} m/s' if after else 'run ended before 60 s'))
    n_shots, bs = shots(rows), beeps(rows)
    shoot = bool(in_states(rows, ['SHOOT']))
    out.append(('Chases and shoots (SHOOT state, 1-3 shots)', verdict(shoot and 1 <= n_shots <= 3),
                f'{n_shots} shots, SHOOT state {"seen" if shoot else "never"}'))
    out.append(('Beeps on each shot', verdict(n_shots >= 1 and len(bs) >= n_shots),
                f'{len(bs)} beep messages for {n_shots} shots'))
    out.append(log_check(lines, 'Stop disarms', disarmed(lines), 'disarm acknowledged' if disarmed(lines) else 'no "disarm: (True" line'))
    return out


def evaluate_j38(rows, lines):
    out = evaluate_common(rows, lines)
    creep = creep_on(lines)
    out.append(log_check(lines, 'LiDAR safety on with creep (safety_creep_mps 0.10)', creep is not None and creep > 0,
                         f'creep {creep:.2f} m/s' if creep is not None else 'no "safety True (creep ...)" line: safety off or old base'))
    bs = [b for b in beeps(rows) if b[2] in ('BEEP', 'ATTEMPTED')] or beeps(rows)
    good = [b for b in bs if b[1] is not None and .03 <= b[1] <= .07]
    out.append(('BEEP at back wall 0.03-0.07 m', verdict(bool(bs) and len(good) == len(bs)),
                ', '.join(f'{b[0]:.1f} s {b[2]} clear {b[1] if b[1] is not None else "?"}' for b in bs) or 'no beep'))
    dock = in_states(rows, ['DOCK', 'BEEP'])
    clears = [g(r, 'drive', 'clear_ahead') for r in dock if g(r, 'drive', 'clear_ahead') is not None]
    out.append(('No contact with the back wall (clear >= 0.02 m in DOCK/BEEP)', verdict(bool(clears) and min(clears) >= .02),
                f'min clear {min(clears):.2f} m' if clears else 'no clear_ahead in DOCK'))
    t_beep = bs[0][0] if bs else math.inf
    rev = [r for r in rows if r['t'] > t_beep and speed(r) is not None and speed(r) < -STILL_MPS]
    undock = bool(in_states([r for r in rows if r['t'] > t_beep], ['UNDOCK']))
    out.append(('Reverses out after the beep', verdict(bool(rev) and undock),
                f'reversing from {rev[0]["t"]:.1f} s, UNDOCK {"seen" if undock else "never"}' if rev else 'no reverse after the beep'))
    out.append(log_check(lines, 'Stop disarms', disarmed(lines), 'disarm acknowledged' if disarmed(lines) else 'no "disarm: (True" line'))
    return out


EVALUATE = {'J29': evaluate_j29, 'J30': evaluate_j30, 'J38': evaluate_j38}


# ---------------------------------------------------------------- page
def follower_peak(csv_path):
    import csv
    try:
        with open(csv_path) as f:
            vs = [abs(float(r['v_meas'])) for r in csv.DictReader(f) if r.get('v_meas') not in (None, '')]
        return max(vs) if vs else None
    except (OSError, ValueError, KeyError):
        return None


def report(rows, settings, lines, test, files):
    out = []
    role = settings.get('role') or '?'
    dur = rows[-1]['t'] if rows else 0.
    result = next((g(r, 'game', 'result') for r in reversed(rows) if g(r, 'game', 'result')), '-')
    out.append(f'EVENT RUN REPORT  {test}  role {role}  {dur:.0f} s from GO  result {result}')
    out.append('  settings: ' + (json.dumps(settings) if settings else '-'))
    for k, v in files.items():
        out.append(f'  {k}: {v or "-"}')
    checks = EVALUATE[test](rows, lines) if test in EVALUATE else []
    n_fail = sum(1 for c in checks if c[1] == 'FAIL')
    out.append('')
    n_na = sum(1 for c in checks if c[1] == 'n/a')
    out.append(f'{test}: {"PASS" if checks and not n_fail else "FAIL"}  ({len(checks) - n_fail - n_na} pass, {n_fail} fail'
               + (f', {n_na} n/a: no event log' if n_na else '') + ')')
    for name, v, detail in checks:
        out.append(f'  {v:4s}  {name:58s} {detail}')
    out.append('')
    out.append('State timeline (s since GO):')
    for t0, t1, st in state_timeline(rows):
        out.append(f'  {t0:6.1f} - {t1:6.1f}  {st}')
    out.append('')
    out.append('Speed per state (drive/status v):     time    peak |v|   median |v| moving')
    for st, (d, vmax, vmed, n) in speed_per_state(rows).items():
        out.append(f'  {st:32s} {d:6.1f} s  {vmax if vmax is not None else float("nan"):5.2f}      {vmed:5.2f} m/s')
    if files.get('follower csv'):
        p = follower_peak(files['follower csv'])
        if p is not None:
            out.append(f'  goal_follower CSV peak v_meas {p:.2f} m/s')
    out.append('')
    stops = safety_stops(rows)
    out.append(f'Safety stops: {len(stops)}' + (f', {sum(s[1] for s in stops):.1f} s in total' if stops else ''))
    for t0, d, c, st in stops:
        out.append(f'  {t0:6.1f} s  {d:5.1f} s  min clear {c if c is not None else "?"} m  in {st}')
    times, n_log = no_progress_aborts(rows, lines)
    out.append(f'No-progress aborts: {max(len(times), n_log)}' + (' at ' + ', '.join(f'{t:.1f} s' for t in times) if times else ''))
    bs = beeps(rows)
    out.append(f'Beeps: {len(bs)} (game shots {shots(rows)})')
    for t, c, st, pose in bs:
        out.append(f'  {t:6.1f} s  in {st:12s} clear {c if c is not None else "?"} m  pose '
                   + (f'({pose[0]:.2f}, {pose[1]:.2f})' if pose else '-'))
    return '\n'.join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--run-log', help='game_go --go run log (default: newest ~/logs/game_go_*.jsonl)')
    ap.add_argument('--event-log', default='~/logs/event_event3.log')
    ap.add_argument('--follower-csv', help='default: newest ~/test_logs/goal_follower_*.csv')
    ap.add_argument('--test', choices=sorted(EVALUATE), help='default: from the role (evader J29, hunter J30, trader J38)')
    ap.add_argument('--out', help='also write the report here')
    a = ap.parse_args(argv)
    run_log = a.run_log or newest('~/logs/game_go_*.jsonl')
    if not run_log:
        print('No game_go run log (~/logs/game_go_*.jsonl). Was the run started with GO (game_go.py --go)?')
        return 2
    rows = load_run_log(run_log)
    ev = os.path.expanduser(a.event_log)
    settings, lines = last_session(open(ev, errors='replace').read()) if os.path.exists(ev) else ({}, [])
    role = settings.get('role') or next((role_from_state(state(r)) for r in rows if role_from_state(state(r))), None)
    test = a.test or ROLE_TEST.get(role)
    if not test:
        print('Cannot tell the test from the logs: give --test J29|J30|J38')
        return 2
    csv_path = a.follower_csv or newest('~/test_logs/goal_follower_*.csv')
    text = report(rows, settings, lines, test, {'run log': run_log, 'event log': ev if lines else None,
                                                'follower csv': csv_path})
    print(text)
    if a.out:
        with open(os.path.expanduser(a.out), 'w') as f:
            f.write(text + '\n')
    return 0


def role_from_state(st):
    """The role from a game state name (when the event log has no settings line)."""
    if st in ('HIDE', 'SCAN') or st.startswith('DEPLOY') or st.startswith('FLEE'):
        return 'evader'
    if st in ('SEARCH', 'GUARD', 'SHOOT', 'SHOT_WAIT'):
        return 'hunter'
    if st in ('DOCK', 'BEEP', 'GO_TO_POST', 'WAIT_POST', 'UNDOCK') or st.startswith('DEPART'):
        return 'trader'
    return None


if __name__ == '__main__':
    sys.exit(main())
