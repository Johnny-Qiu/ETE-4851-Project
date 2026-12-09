"""event_run_report.py on synthetic car logs: python -m pytest -q johnny/diagnostics/test_event_run_report.py"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import event_run_report as rep  # noqa: E402

WALL0 = 1796832000.0


def tick(t, st, pose, v, shots=0, clear=None, stop=False, follower='DRIVING', beeps=None, result=''):
    return dict(t=round(t, 2), wall=round(WALL0 + t, 2), pose=list(pose),
                game=dict(state=st, shots=shots, result=result), follower=dict(state=follower),
                drive=dict(v=v, safety_stop=stop, clear_ahead=clear, reason='Safety limit' if stop else ''),
                beeps=beeps)


def event_log(role, extra=()):
    return '\n'.join([
        'old session line that must be ignored',
        '==== 2026-12-09 10:00:00 start ' + json.dumps(dict(role=role, controller='simple', max_speed=1.5)),
        '[base_node]: safety True (creep 0.10 m/s)' if role == 'trader' else '[base_node]: safety True',
        '  OK   base node (drive/status)         armed FW9 clear_ahead 3.2',
        'READY after 41 s of checking. Start the game (GO) at the referee signal.',
        *extra,
        'GAME DONE: evader_wins_extracted',
        "game reset: (True, '')",
        "disarm: (True, 'disarmed')"])


def evader_rows(hide=(12.0, 0.5), park_err=0.1, drift=False, wander=False):
    rows, t = [], 0.
    while t < 4.:                                           # scan turn: reverse on lock, yaw 0 -> pi
        rows.append(tick(t, 'SCAN', (0., 0., math.pi * t / 4.), -0.4)); t += .1
    start, end = (0., 0.), (hide[0] - park_err, hide[1])
    n = 160
    for i in range(n):                                      # DEPLOY 16 s, straight (or a zigzag)
        f = i / n
        y = start[1] + f * (end[1] - start[1]) + (2.5 * math.sin(f * 12) if wander else 0.)
        rows.append(tick(t, 'DEPLOY', (start[0] + f * (end[0] - start[0]), y, 0.), 0.8)); t += .1
    while t < 80.:                                          # HIDE
        dx = 0.3 * (t - 20.) / 60. if drift else 0.
        rows.append(tick(t, 'HIDE', (end[0] + dx, end[1], 0.), 0.06 if drift else 0.0, follower='SUCCEEDED')); t += .1
    while t < 95.:                                          # FLEE, one 1.2 s safety stop at 85 s
        stop = 85. <= t < 86.2
        rows.append(tick(t, 'FLEE', (end[0] + (t - 80.), end[1], 0.), 0. if stop else 1.42, clear=0.08 if stop else 2.,
                         stop=stop)); t += .1
    rows.append(tick(t, 'DONE', (end[0] + 15., end[1], 0.), 0., result='evader_wins_extracted'))
    return rows


def test_j29_pass_on_a_clean_evader_run():
    lines = rep.last_session(event_log('evader', ['[event_runner]: Evader hide (12.00, 0.50) m [random, seed 8]']))[1]
    checks = rep.evaluate_j29(evader_rows(), lines)
    assert all(c[1] == 'PASS' for c in checks), checks
    sp = rep.speed_per_state(evader_rows())
    assert abs(sp['FLEE'][1] - 1.42) < 1e-9 and sp['HIDE'][1] == 0.
    stops = rep.safety_stops(evader_rows())
    assert len(stops) == 1 and abs(stops[0][1] - 1.1) < .15 and stops[0][2] == .08 and stops[0][3] == 'FLEE'


def test_j29_fails_on_drift_wander_far_park_and_missing_ready():
    text = event_log('evader', ['[event_runner]: Evader hide (12.00, 0.50) m']).replace('READY after', 'NOT READY:')
    lines = rep.last_session(text)[1]
    checks = dict((c[0], c[1]) for c in rep.evaluate_j29(evader_rows(park_err=0.9, drift=True, wander=True), lines))
    assert checks['READY, no FAIL lines'] == 'FAIL'
    assert checks['Parks at the hide (< 0.5 m)'] == 'FAIL'
    assert checks['Parks still in HIDE (|v| <= 0.05 m/s, drift <= 0.10 m)'] == 'FAIL'
    assert checks['Drives there without wandering (path <= 1.4 x direct + 1 m)'] == 'FAIL'
    assert checks['Scan turn (SCAN, >= 150 deg)'] == 'PASS'


def hunter_rows(beep=True, moved_early=False):
    rows, t, shots = [], 0., 0
    while t < 100.:
        if t < 60.:
            st, v = 'START', (0.3 if moved_early and 20. < t < 21. else 0.)
        elif t < 75.:
            st, v = 'SEARCH', 0.9
        elif t < 76.:
            st, v = 'SHOOT', 0.
        else:
            st, v = 'SHOT_WAIT', 0.
        b = None
        if st == 'SHOOT' and shots == 0:
            shots = 1
            b = [dict(wall=round(WALL0 + t + .03, 3), msg='{"duration_s": 0.5}')] if beep else None
        rows.append(tick(t, st, (max(0., t - 60.) * .9, 0., 0.), v, shots=shots, beeps=b)); t += .1
    return rows


def test_j30_pass_and_fails_without_beep_or_when_it_moves_in_the_minute():
    lines = rep.last_session(event_log('hunter'))[1]
    assert all(c[1] == 'PASS' for c in rep.evaluate_j30(hunter_rows(), lines))
    bad = dict((c[0], c[1]) for c in rep.evaluate_j30(hunter_rows(beep=False, moved_early=True), lines))
    assert bad['Beeps on each shot'] == 'FAIL'
    assert bad['Still for the deployment minute (|v| <= 0.05 m/s to 58 s)'] == 'FAIL'
    assert bad['Chases and shoots (SHOOT state, 1-3 shots)'] == 'PASS'


def trader_rows(beep_clear=0.05, contact=False):
    rows, t = [], 0.
    while t < 10.:
        rows.append(tick(t, 'GO_TO_POST', (t * .5, 0., 0.), 0.5, clear=3.)); t += .1
    clear = 1.0
    while clear > beep_clear + 1e-9:                         # DOCK: creep to the wall, reflex holds at 0.12 m first
        stop = 0.10 < clear <= 0.12
        clear = round(clear - (0.004 if stop else 0.02), 3)
        rows.append(tick(t, 'DOCK', (5. + (1. - clear), 0., 0.), 0.10 if stop else 0.3,
                         clear=0.0 if contact and clear < .06 else clear, stop=stop)); t += .1
    rows.append(tick(t, 'BEEP', (5.95, 0., 0.), 0., shots=1, clear=beep_clear,
                     beeps=[dict(wall=round(WALL0 + t + .02, 3), msg='{"duration_s": 0.5}')])); t += .1
    while t < 30.:
        rows.append(tick(t, 'UNDOCK', (5.95 - (t - 20.) * .3, 0., 0.), -0.3, shots=1, clear=0.3)); t += .1
    return rows


def test_j38_pass_creep_beep_in_window_and_reverse_out():
    lines = rep.last_session(event_log('trader'))[1]
    checks = rep.evaluate_j38(trader_rows(), lines)
    assert all(c[1] == 'PASS' for c in checks), checks
    b = rep.beeps(trader_rows())
    assert len(b) == 1 and b[0][1] == 0.05 and b[0][2] == 'BEEP'


def test_j38_fails_on_beep_outside_window_contact_and_safety_without_creep():
    lines = rep.last_session(event_log('trader').replace(' (creep 0.10 m/s)', ''))[1]
    checks = dict((c[0], c[1]) for c in rep.evaluate_j38(trader_rows(beep_clear=0.12, contact=False), lines))
    assert checks['BEEP at back wall 0.03-0.07 m'] == 'FAIL'
    assert checks['LiDAR safety on with creep (safety_creep_mps 0.10)'] == 'FAIL'
    hit = dict((c[0], c[1]) for c in rep.evaluate_j38(trader_rows(contact=True), lines))
    assert hit['No contact with the back wall (clear >= 0.02 m in DOCK/BEEP)'] == 'FAIL'


def test_aborts_from_run_log_and_event_log():
    rows = evader_rows()
    for r in rows[50:52]:
        r['follower']['state'] = 'ABORTED: no progress for 10 s'
    for r in rows[90:91]:
        r['follower']['state'] = 'ABORTED: no progress for 10 s'
    times, n_log = rep.no_progress_aborts(rows, ['[goal_follower]: goal ended: ABORTED: no progress for 10 s'] * 2)
    assert len(times) == 2 and n_log == 2


def test_main_end_to_end_on_files(tmp_path, capsys):
    run = tmp_path / 'game_go_20261209_100000.jsonl'
    run.write_text('\n'.join(json.dumps(r) for r in evader_rows()) + '\n{"t": 9')   # last line cut off
    ev = tmp_path / 'event_event3.log'
    ev.write_text(event_log('evader', ['[event_runner]: Evader hide (12.00, 0.50) m [random, seed 8]']))
    out = tmp_path / 'report.txt'
    assert rep.main(['--run-log', str(run), '--event-log', str(ev), '--follower-csv', str(tmp_path / 'none.csv'),
                     '--out', str(out)]) == 0
    text = out.read_text()
    assert 'J29: PASS' in text and 'Safety stops: 1' in text and 'FLEE' in text
    assert 'J29: PASS' in capsys.readouterr().out


def test_criteria_from_a_missing_event_log_are_na_not_fail():
    checks = dict((c[0], c[1]) for c in rep.evaluate_j38(trader_rows(), []))
    assert checks['READY, no FAIL lines'] == 'n/a' and checks['Stop disarms'] == 'n/a'
    assert checks['BEEP at back wall 0.03-0.07 m'] == 'PASS'
    text = rep.report(trader_rows(), {}, [], 'J38', {'run log': 'x'})
    assert 'J38: PASS' in text
