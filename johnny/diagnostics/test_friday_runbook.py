"""docs/FRIDAY_RUNBOOK.md still matches the code: python -m pytest -q johnny/diagnostics/test_friday_runbook.py

Every `ros2 launch <pkg> <file> name:=value` line must name a launch file that exists and declare each argument; every
`python3 ~/ETE-4851-Project/<script>` line must name an existing script that knows each --flag; the constants the runbook
quotes (waits, prestage, turn guard, dashboard Hunter tracker args) must equal the code's. No ROS needed.
"""
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
RUNBOOK = REPO / 'docs' / 'FRIDAY_RUNBOOK.md'
SRC = REPO / 'ros2_ws' / 'src'
sys.path.insert(0, str(REPO / 'johnny' / 'drive_dashboard'))


def runbook_lines():
    text = RUNBOOK.read_text(encoding='utf-8')
    out, fenced = [], False
    for line in text.splitlines():
        if line.strip().startswith('```'):
            fenced = not fenced
        elif fenced and line.strip():
            out.append(line.strip())
    return text, out


def commands(lines):
    """(kind, target, args) per command; `| tee ...`, `2>&1` and env-var prefixes are dropped."""
    out = []
    for line in lines:
        line = line.split('|')[0].replace('2>&1', '').strip()
        line = re.sub(r'^(?:[A-Z_]+=\S+\s+)+', '', line)
        m = re.match(r'ros2 launch (\S+) (\S+)((?:\s+\S+:=\S+)*)\s*$', line)
        if m:
            out.append(('launch', (m.group(1), m.group(2)), re.findall(r'(\S+?):=(\S+)', m.group(3))))
            continue
        m = re.match(r'python3 ~/ETE-4851-Project/(\S+\.py)((?:\s+\S+)*)\s*$', line)
        if m:
            out.append(('script', m.group(1), [(f, None) for f in re.findall(r'(--[a-z0-9-]+)', m.group(2))]))
    return out


def test_runbook_has_the_commands():
    _, lines = runbook_lines()
    cmds = commands(lines)
    launches = {c[1] for c in cmds if c[0] == 'launch'}
    assert ('robot_navigation', 'events_car.launch.py') in launches
    assert ('robot_bringup', 'game_car.launch.py') in launches
    assert ('robot_bringup', 'car.launch.py') in launches
    assert ('robot_bringup', 'race_car.launch.py') in launches
    assert sum(c[0] == 'script' for c in cmds) >= 8
    assert sum(c[0] == 'launch' for c in cmds) >= 9   # incl. the three J38 lines that end in `2>&1 | tee`
    j38 = [c for c in cmds if c[0] == 'launch' and ('post_localize', 'true') in c[2]]
    assert j38, 'the J38 game_car line is not parsed'


def test_every_launch_line_matches_a_launch_file():
    _, lines = runbook_lines()
    for kind, target, args in commands(lines):
        if kind != 'launch':
            continue
        pkg, name = target
        path = SRC / pkg / 'launch' / name
        assert path.is_file(), f'{pkg}/{name} does not exist'
        src = path.read_text(encoding='utf-8')
        for arg, _ in args:
            assert re.search(r"""['"]%s['"]""" % re.escape(arg), src), f'{name} declares no argument {arg}'


def test_every_script_line_matches_a_script():
    _, lines = runbook_lines()
    for kind, target, flags in commands(lines):
        if kind != 'script':
            continue
        path = REPO / target
        assert path.is_file(), f'{target} does not exist'
        src = path.read_text(encoding='utf-8')
        for flag, _ in flags:
            assert f"'{flag}'" in src, f'{target} has no option {flag}'


def test_quoted_constants_equal_the_code():
    text, _ = runbook_lines()
    trader = (SRC / 'robot_navigation/robot_navigation/trader.py').read_text(encoding='utf-8')
    assert re.search(r'^PERCEPTION_WAIT_S=6\.', trader, re.M) and 'PERCEPTION_WAIT_S 6 s' in text
    assert re.search(r'^OCCUPIED_WAIT_S=25\.', trader, re.M) and 'OCCUPIED_WAIT_S 25 s' in text
    assert re.search(r'^PRESTAGE_HEADING_SIMPLE_RAD=\.8', trader, re.M) and 'prestage heading 0.8 rad' in text
    game = (SRC / 'robot_bringup/launch/game_car.launch.py').read_text(encoding='utf-8')
    assert "('post_fix_max_turn_rad_s', '0.2')" in game and 'post_fix_max_turn_rad_s` 0.2' in text
    assert "('post_localize', 'false')" in game and "('tracker_max_range', '8.0')" in game
    car = (SRC / 'robot_bringup/launch/car.launch.py').read_text(encoding='utf-8')
    assert "('safety_creep_mps', '0.0')" in car and 'safety_creep_mps:=0.10' in text
    ev = (SRC / 'robot_navigation/launch/events.launch.py').read_text(encoding='utf-8')
    assert "('1.5' if get('role')=='evader' else '1.0')" in ev
    assert "'max_speed':'1.0'" in (SRC / 'robot_navigation/launch/events_car.launch.py').read_text(encoding='utf-8')
    rep = (REPO / 'johnny/diagnostics/event_run_report.py').read_text(encoding='utf-8')
    assert "EVALUATE = {'J29': evaluate_j29, 'J30': evaluate_j30, 'J38': evaluate_j38}" in rep


def test_hunter_tracker_args_equal_the_dashboard():
    import event_runner
    text, _ = runbook_lines()
    settings = event_runner.check_settings('event3', dict(role='hunter'))
    assert settings['hunter_tracker_m'] == 12 and settings['controller'] == 'simple'
    main, _ = event_runner.commands('event3', settings)
    tail = 'tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24'
    assert tail in main and tail in text
    assert 'ros2 launch robot_bringup car.launch.py surface:=grass' in main
    assert 'event_runner.py EVENTS' in text
    assert event_runner.EVENTS['race']['settings']['course_length_m']['default'] == 28.96


def test_race_card_runs_the_runbook_lane_filter_line():
    import event_runner
    _, lines = runbook_lines()
    hand = next(a for k, t, a in commands(lines) if k == 'launch' and t == ('robot_bringup', 'race_car.launch.py'))
    main, _ = event_runner.commands('race', event_runner.check_settings('race', {}))
    card = dict(re.findall(r'(\S+?):=(\S+)', main))
    assert dict(hand) == card, 'the hand-typed race line differs from what the dashboard card launches'
    assert card['lane_filter'] == 'true' and card['course_length_m'] == '28.96' and card['speed_fraction'] == '0.5'


def test_event3_max_speed_defaults_match_the_runbook():
    import event_runner
    text, lines = runbook_lines()
    for role, speed in (('evader', '1.5'), ('hunter', '1.6')):
        main, _ = event_runner.commands('event3', event_runner.check_settings('event3', dict(role=role)))
        sent = re.search(r'role:=%s .*?max_speed:=(\S+)' % role, main)
        assert sent and float(sent.group(1)) == float(speed), role
    # the by-hand Evader line in the runbook carries the same value the dashboard sends
    hand = [a for k, t, a in commands(lines) if k == 'launch' and t[1] == 'events_car.launch.py']
    by_role = {dict(h)['role']: float(dict(h)['max_speed']) for h in hand if dict(h)['role'] in ('evader', 'hunter')}
    assert by_role == {'evader': 1.5, 'hunter': 1.6}
    assert 'dashboard Max speed 0 sends 1.5 for the Evader' in text


def test_trader_card_equals_the_runbook_j38_lines():
    import event_runner
    _, lines = runbook_lines()
    hand = [(t, dict(a)) for k, t, a in commands(lines) if k == 'launch']
    main, _ = event_runner.commands('trader', event_runner.check_settings('trader', {}))
    card = [((m.group(1), m.group(2)), dict(re.findall(r'(\S+?):=(\S+)', m.group(3))))
            for m in re.finditer(r'ros2 launch (\S+) (\S+)((?:\s+\S+:=\S+)*)', main)]
    assert len(card) == 3
    for target, args in card:
        norm = {k: (float(v) if re.fullmatch(r'-?[\d.]+', v) else v) for k, v in args.items()}
        assert any(t == target and {k: (float(v) if re.fullmatch(r'-?[\d.]+', v) else v) for k, v in a.items()} == norm
                   for t, a in hand), f'the Trader card launches {target} {args} but the runbook has no such line'
    assert event_runner.EVENTS['trader']['ready'] and 'J38 pending' in event_runner.EVENTS['trader']['label']


def test_trader_block_layout_is_plumbed_and_the_card_line_is_in_the_runbook():
    import json
    import event_runner
    text, lines = runbook_lines()
    launch = lambda n: (SRC / 'robot_navigation/launch' / n).read_text(encoding='utf-8')   # noqa: E731
    assert "'trader_block_layout':''" in launch('events_car.launch.py')         # declared with an empty default ...
    assert 'args={name:LaunchConfiguration(name) for name in defaults}' in launch('events_car.launch.py')   # ... and passed on
    ev = launch('events.launch.py')
    assert "DeclareLaunchArgument('trader_block_layout',default_value='')" in ev
    assert "if get('trader_block_layout'):params[0]['trader_block_layout']=get('trader_block_layout')" in ev
    layouts = json.loads((SRC / 'robot_navigation/config/event4_blocks.json').read_text())['layouts']
    assert event_runner.EVENTS['trader']['settings']['blocks']['choices'] == ['none'] + list(layouts)
    main, _ = event_runner.commands('trader', event_runner.check_settings('trader', {'blocks': 'proposal'}))
    card = re.search(r'ros2 launch robot_navigation events_car.launch.py ((?:\S+:=\S+ ?)+)', main).group(1).split()
    hand = [a for k, t, a in commands(lines) if k == 'launch' and ('trader_block_layout', 'proposal') in a]
    assert len(hand) == 1 and [f'{k}:={v}' for k, v in hand[0]] == card, 'card line != runbook line with blocks'
    for needle in ("organisers' announced layout", '38/40', '99/100', 'event4_blocks.json',
                   'tell_trader_blocks=True', 'trader2d.py'):
        assert needle in text, needle
    t2d = (REPO / 'simulation/trader2d/trader2d.py').read_text(encoding='utf-8')
    assert 'tell_trader_blocks: bool = True' in t2d and "'--blocks', default='proposal'" in t2d


def test_trader_stuck_attempt_is_on_in_the_card_runbook_and_friday_card():
    """TRADER_BLOCKED_CLOSE=0.1 in front of every Trader events_car line (card default on; code default off)."""
    import event_runner
    main, _ = event_runner.commands('trader', event_runner.check_settings('trader', {}))
    assert 'TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader' in main
    text, lines = runbook_lines()
    trader = [l for l in lines if 'events_car.launch.py role:=trader' in l]
    assert trader and all('TRADER_BLOCKED_CLOSE=0.1 ros2 launch' in l or 'TRADER_MIN_REQUEST' in l for l in trader), trader
    card = (REPO / 'docs' / 'FRIDAY_CARD.md').read_text(encoding='utf-8')
    assert 'TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple\n' in card
    src = (SRC / 'robot_navigation/robot_navigation/trader.py').read_text(encoding='utf-8')
    assert 'def blocked_close_setting():' in src and 'STUCK_S=20.' in src
    assert 'Kill switch: Stuck-post attempt `off`' in text


def test_trader_exit_by_180_is_on_in_the_card_runbook_and_friday_card():
    """TRADER_EXIT_BY=180 (heat 3:00) at the start of every Trader events_car line (card default on; code default off)."""
    import event_runner
    main, _ = event_runner.commands('trader', event_runner.check_settings('trader', {}))
    assert '& TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader' in main
    text, lines = runbook_lines()
    trader = [l for l in lines if 'events_car.launch.py role:=trader' in l]
    assert trader and all(l.startswith('TRADER_EXIT_BY=180 ') for l in trader), trader
    card = (REPO / 'docs' / 'FRIDAY_CARD.md').read_text(encoding='utf-8')
    assert card.count('TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader') == 2
    assert 'Exit by 3:00 `off`' in card
    src = (SRC / 'robot_navigation/robot_navigation/trader.py').read_text(encoding='utf-8')
    assert 'def exit_by_setting():' in src and "os.environ.get('TRADER_EXIT_BY'" in src
    assert 'Kill switch: Exit by 3:00 `off`' in text


def test_trader_crab_dodge_card_default_off_until_its_gate_passes():
    """Crab dodge: card default off (T2 review, O9); on adds both args; the launch default is off too."""
    import event_runner
    on, _ = event_runner.commands('trader', event_runner.check_settings('trader', {'crab_dodge': 'on'}))
    off, _ = event_runner.commands('trader', event_runner.check_settings('trader', {}))
    assert 'allow_crab:=true' in on and 'trader_crab_dodge:=true' in on
    assert 'allow_crab' not in off and 'trader_crab_dodge' not in off
    assert "'trader_crab_dodge':'false'" in (SRC / 'robot_navigation/launch/events_car.launch.py').read_text(encoding='utf-8')
    text, _ = runbook_lines()
    assert 'Kill switch: Crab dodge `off`' in text
