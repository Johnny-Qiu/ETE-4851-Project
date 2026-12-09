"""game_go --go run log (no ROS needed): python -m pytest -q johnny/event3/test_game_go.py"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from game_go import RunLog, tick_record  # noqa: E402


def test_run_log_writes_one_json_line_per_tick(tmp_path):
    log = RunLog(str(tmp_path))
    assert log.path and log.path.endswith('.jsonl')
    data = {'game': {'state': 'DEPLOY', 'shots': 0}, 'follower': {'state': 'DRIVING'},
            'drive': {'v': 0.81, 'safety_stop': False, 'clear_ahead': 1.4, 'reason': ''}}
    log.write(tick_record(1.234567, 1796832000.5, data, (1.0, 2.0, 0.5), []))
    log.write(tick_record(1.3, 1796832000.6, data, None, [dict(wall=1796832000.55, msg='{"duration_s": 0.5}')]))
    log.close()
    rows = [json.loads(line) for line in open(log.path)]
    assert [r['t'] for r in rows] == [1.235, 1.3]
    assert rows[0]['drive']['clear_ahead'] == 1.4 and rows[0]['pose'] == [1.0, 2.0, 0.5] and rows[0]['beeps'] is None
    assert rows[1]['pose'] is None and rows[1]['beeps'][0]['msg'].startswith('{')


def test_run_log_off_and_unwritable_dir_never_raise(tmp_path):
    off = RunLog('')
    off.write({'t': 0})
    assert off.path is None
    blocker = tmp_path / 'file'
    blocker.write_text('x')
    bad = RunLog(str(blocker / 'sub'))     # a file where the folder should be
    bad.write({'t': 0})
    bad.close()
    assert bad.f is None
