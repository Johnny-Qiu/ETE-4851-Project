"""EventRunner with fake processes: no car, no ROS, no serial port.
Run: python3 -m unittest johnny/drive_dashboard/test_event_runner.py"""
import io
import json
import signal
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import event_runner  # noqa: E402
from event_runner import EventRunner, check_settings  # noqa: E402


class FakePopen:
    made = []

    def __init__(self, argv, stdin=None, stdout=None, stderr=None, start_new_session=False):
        self.argv, self.pid, self.returncode = argv, 1000 + len(FakePopen.made), None
        self.stdin = io.BytesIO()
        self.stdout = io.BytesIO(b'hello\rprogress 1\nline two\n')
        self.signals = []
        FakePopen.made.append(self)

    def poll(self):
        return self.returncode


def fake_signal(proc, sig):
    proc.p.signals.append(sig)
    if sig == signal.SIGINT:
        proc.p.returncode = 130


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def wait_for(cond, s=2.0):
    end = time.time() + s
    while time.time() < end and not cond():
        time.sleep(0.02)
    return cond()


class EventRunnerTests(unittest.TestCase):
    def setUp(self):
        FakePopen.made = []
        self._sig = event_runner.Proc.signal
        event_runner.Proc.signal = fake_signal
        self.calls = []
        self.tmp = tempfile.TemporaryDirectory()
        self.clock = Clock()
        self.r = EventRunner(lambda: self.calls.append('release'), lambda: self.calls.append('reopen'),
                             popen=FakePopen, log_dir=self.tmp.name, clock=self.clock,
                             status_file=Path(self.tmp.name) / 'tug_status.json')

    def tearDown(self):
        event_runner.Proc.signal = self._sig
        self.tmp.cleanup()

    def touch_loop(self):
        self.r.touch()

    def test_tug_start_releases_port_runs_demo_and_stop_disarms_and_reopens(self):
        self.r.start('tug', {'duty': 60})
        self.assertEqual(self.calls, ['release'])
        self.assertEqual(self.r.phase, 'running')
        cmd = FakePopen.made[0].argv[2]
        self.assertIn('high_school_demo.py', cmd)
        self.assertIn('--duty 60', cmd)
        self.assertTrue(wait_for(lambda: any('line two' in l for l in self.r.snapshot()['lines'])))
        self.assertTrue(any('progress 1' in l for l in self.r.snapshot()['lines']))   # \r updates split
        self.r.stop('test')
        self.assertEqual(FakePopen.made[0].signals, [signal.SIGINT])                    # Ctrl+C first
        self.assertEqual(self.calls, ['release', 'reopen'])
        self.assertEqual((self.r.phase, self.r.event), ('idle', 'teleop'))

    def test_refuses_not_ready_demo_bad_settings_and_double_start(self):
        for ev in ('teleop', 'nope'):
            with self.assertRaises(ValueError):
                self.r.start(ev)
        with self.assertRaises(ValueError):
            self.r.start('tug', {'duty': 150})
        with self.assertRaises(ValueError):
            self.r.start('race', {'speed_fraction': 0.6})
        self.assertEqual(self.calls, [])                       # port never released for a refused start
        self.r.start('tug', {})
        with self.assertRaises(ValueError):
            self.r.start('race', {})
        demo = EventRunner(lambda: None, lambda: None, popen=FakePopen, log_dir=self.tmp.name, demo=True)
        with self.assertRaises(ValueError):
            demo.start('tug', {})
        self.r.stop('test')

    def test_settings_defaults(self):
        self.assertEqual(check_settings('tug', {}), {'duty': 100})
        self.assertEqual(check_settings('race', {}), {'course_length_m': 28.96, 'speed_fraction': 0.5, 'lane_filter': 'true'})

    def test_trader_card_is_the_j38_stack(self):
        self.assertTrue(event_runner.EVENTS['trader']['ready'])
        self.assertIn('J38 pending', event_runner.EVENTS['trader']['label'])
        d = check_settings('trader', {})
        self.assertEqual(d, {'start_x': 0.0, 'start_y': 0.0, 'start_yaw_deg': 0, 'safety': 'creep', 'blocks': 'none',
                             'crab_dodge': 'off', 'stuck_attempt': 'on', 'exit_by': 'on'})   # crab dodge OFF until its gate passes (O9)
        main, go = event_runner.commands('trader', d)
        for part in ('ros2 launch robot_bringup car.launch.py surface:=grass safety_creep_mps:=0.10 &',
                     'ros2 launch robot_bringup game_car.launch.py start_x:=0.0 start_y:=0.0 start_yaw:=0.0000 '
                     'post_localize:=true beeper_dry_run:=false &',
                     'ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple &',
                     'game_go.py" --check --wait 150'):
            self.assertIn(part, main)
        self.assertTrue(go.endswith('game_go.py" --go --max-s 190'))
        self.assertIn('& TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader', main)
        no_exit, _ = event_runner.commands('trader', check_settings('trader', {'exit_by': 'off'}))
        self.assertNotIn('TRADER_EXIT_BY', no_exit)
        self.assertIn('& TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader', no_exit)
        no_stuck, _ = event_runner.commands('trader', check_settings('trader', {'stuck_attempt': 'off'}))
        self.assertNotIn('TRADER_BLOCKED_CLOSE', no_stuck)
        off, _ = event_runner.commands('trader', check_settings('trader', {'safety': 'off', 'start_yaw_deg': 90, 'start_x': -1.5}))
        self.assertIn('car.launch.py surface:=grass safety:=false &', off)
        self.assertNotIn('safety_creep_mps', off)
        self.assertIn('start_x:=-1.5 start_y:=0.0 start_yaw:=1.5708 post_localize:=true', off)
        self.assertNotIn('trader_block_layout', main)            # default = today's car behaviour
        blk, _ = event_runner.commands('trader', check_settings('trader', {'blocks': 'proposal'}))
        self.assertIn('role:=trader controller:=simple trader_block_layout:=proposal &', blk)
        cfg = json.loads((Path(__file__).resolve().parents[2] / 'ros2_ws/src/robot_navigation/config/event4_blocks.json').read_text())
        self.assertEqual(event_runner.EVENTS['trader']['settings']['blocks']['choices'], ['none'] + list(cfg['layouts']))
        for bad in ({'blocks': 'loop'}, {'safety': 'maybe'}, {'start_x': 99}, {'start_yaw_deg': 400}, {'start_y': 'a'}):
            with self.assertRaises(ValueError):
                check_settings('trader', bad)

    def test_trader_start_go_stop_reuses_the_event3_flow(self):
        self.r.start('trader', {})
        self.assertEqual(self.r.phase, 'ready')
        self.assertIn('post_localize:=true', FakePopen.made[0].argv[2])
        self.r.go()
        self.assertIn('game_go.py" --go', FakePopen.made[1].argv[2])
        self.assertEqual(self.r.phase, 'racing')
        self.r.stop('test')
        self.assertEqual(self.calls, ['release', 'reopen'])

    def test_race_lane_filter_default_on_and_off_switch(self):
        main, go = event_runner.commands('race', check_settings('race', {}))
        self.assertIn('lane_filter:=true finish_odom_extension_m:=0.10 filter_rear_lane_jumps:=true lane_lookahead_per_mps:=1.4', main)
        self.assertIn('race_go.py" --timeout 90', go)
        main, _ = event_runner.commands('race', check_settings('race', {'lane_filter': 'false'}))
        self.assertNotIn('lane_filter', main)
        with self.assertRaises(ValueError):
            check_settings('race', {'lane_filter': 'maybe'})

    def test_event3_max_speed_defaults_by_role_and_can_be_overridden(self):
        ev = lambda **k: event_runner.commands('event3', check_settings('event3', k))[0]   # noqa: E731
        self.assertEqual(check_settings('event3', {})['max_speed'], 0)
        self.assertIn('role:=evader block_layout:=ccw controller:=simple max_speed:=1.5 evader_profile:=typical', ev(role='evader'))
        self.assertRegex(ev(role='hunter'), r'role:=hunter block_layout:=ccw controller:=simple max_speed:=1\.6 ')
        self.assertIn('max_speed:=1.2 evader_profile', ev(role='evader', max_speed=1.2))
        self.assertIn('max_speed:=1.5 ', ev(role='hunter', max_speed=1.5))

    def test_race_go_answers_yes_then_back_to_ready_when_race_go_exits(self):
        self.r.start('race', {'speed_fraction': 1.0})
        self.assertEqual(self.r.phase, 'ready')
        self.assertIn('race_car.launch.py course_length_m:=28.96 speed_fraction:=1 lane_filter:=true '
                      'finish_odom_extension_m:=0.10 filter_rear_lane_jumps:=true lane_lookahead_per_mps:=1.4', FakePopen.made[0].argv[2])
        self.r.go()
        go = FakePopen.made[1]
        self.assertIn('race_go.py', go.argv[2])
        self.assertEqual(go.stdin.getvalue(), b'y\n')
        self.assertEqual(self.r.phase, 'racing')
        with self.assertRaises(ValueError):
            self.r.go()
        go.returncode = 0
        self.assertTrue(wait_for(lambda: self.r.phase == 'ready'))
        self.r.stop('test')
        self.assertEqual(FakePopen.made[0].signals, [signal.SIGINT])
        self.assertEqual(self.calls, ['release', 'reopen'])

    def test_event3_every_background_program_gets_the_workspace(self):
        """Run the real Event 3 bash line with stub ros2 / python3: all 3 launches and the check must see the
        sourced workspace (2026-12-09 car: only car.launch did, the rest said 'package not found')."""
        import shutil, subprocess, tempfile
        if not shutil.which('bash'):
            self.skipTest('no bash')
        self.r.start('event3', {'role': 'evader'})
        cmd = FakePopen.made[0].argv[2]
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / 'ETE-4851-Project/ros2_ws/install').mkdir(parents=True)
            (d / 'ETE-4851-Project/ros2_ws/install/setup.bash').write_text('export WS=sourced\n')
            (d / 'ros.bash').write_text(':\n')
            (d / 'bin').mkdir()
            for name in ('ros2', 'python3'):
                (d / 'bin' / name).write_text('#!/bin/sh\necho "' + name + ' WS=$WS"\n')
                (d / 'bin' / name).chmod(0o755)
            out = subprocess.run(['bash', '-c', cmd.replace('/opt/ros/lyrical/setup.bash', str(d / 'ros.bash'))],
                                 env={'HOME': str(d), 'PATH': f'{d}/bin:/usr/bin:/bin'}, capture_output=True,
                                 text=True, timeout=20).stdout.split('\n')
        self.assertEqual(sorted(x for x in out if x), ['python3 WS=sourced'] + ['ros2 WS=sourced'] * 3)

    def test_event3_launches_stack_then_go_runs_game_go(self):
        for bad in ({'role': 'both'}, {'block_layout': 'x'}, {'controller': 'nav'}, {'max_speed': 3},
                    {'start_yaw_deg': 400}, {'role': 1}):
            with self.assertRaises(ValueError):
                self.r.start('event3', bad)
        self.assertEqual(self.calls, [])
        self.r.start('event3', {'role': 'evader', 'block_layout': 'cw', 'evader_profile': 'strong_tall',
                                'start_yaw_deg': 90})
        self.assertEqual(self.r.phase, 'ready')
        cmd = FakePopen.made[0].argv[2]
        for part in ('car.launch.py surface:=grass', 'game_car.launch.py start_yaw:=1.5708 beeper_dry_run:=false',
                     'events_car.launch.py role:=evader block_layout:=cw controller:=simple max_speed:=1.5',
                     'evader_profile:=strong_tall', 'game_go.py" --check --wait 150'):
            self.assertIn(part, cmd)
        self.assertNotIn('tracker_max_range', cmd)   # Evader keeps the 8 m tracker
        self.r.go()
        go = FakePopen.made[1]
        self.assertIn('game_go.py" --go', go.argv[2])
        self.assertEqual(self.r.phase, 'racing')
        go.returncode = 0
        self.assertTrue(wait_for(lambda: self.r.phase == 'ready'))
        self.assertIn('Game over', self.r.message)
        self.r.stop('test')
        self.assertEqual(self.calls, ['release', 'reopen'])

    def test_event3_hunter_gets_no_evader_profile(self):
        main, _ = event_runner.commands('event3', check_settings('event3', {'role': 'hunter', 'controller': 'mppi'}))
        self.assertNotIn('evader_profile', main)
        self.assertIn('controller:=mppi', main)
        self.assertIn('tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24', main)   # Hunter default 12 m
        main, _ = event_runner.commands('event3', check_settings('event3', {'role': 'hunter',
                                                                            'hunter_tracker_m': 8}))
        self.assertNotIn('tracker_max_range', main)
        self.assertNotIn('tracker_clutter_filter', main)   # off by default
        main, _ = event_runner.commands('event3', check_settings('event3', {'role': 'hunter',
                                                                            'hunter_clutter_filter': 'true'}))
        self.assertIn('tracker_clutter_filter:=true', main)
        with self.assertRaises(ValueError):
            check_settings('event3', {'hunter_tracker_m': 10})

    def test_stop_order_race_go_before_launch(self):
        self.r.start('race', {})
        self.r.go()
        order = []
        event_runner.Proc.signal = lambda proc, sig: (order.append(proc.name), fake_signal(proc, sig))
        self.r.stop('test')
        self.assertEqual(order, ['race_go', 'race'])

    def test_page_lease_stops_event(self):
        self.r.start('tug', {})
        self.clock.t += event_runner.LEASE_S + 1
        self.assertTrue(wait_for(lambda: self.r.phase == 'idle'))
        self.assertIn('page not seen', self.r.message)
        self.assertEqual(self.calls, ['release', 'reopen'])

    def test_program_exit_returns_to_teleop(self):
        self.r.start('tug', {})
        FakePopen.made[0].returncode = 1
        self.assertTrue(wait_for(lambda: self.r.phase == 'idle'))
        self.assertEqual(self.calls, ['release', 'reopen'])


if __name__ == '__main__':
    unittest.main()
