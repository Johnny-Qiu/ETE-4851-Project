"""Event programs started and stopped from the dashboard page (johnny/dev).

The dashboard's WASD bridge holds the Nucleo serial port. Starting an event releases it (the bridge disarms and
closes the port), runs the event's own program(s), and reopens the bridge when the event stops.

  tug     johnny/tug_of_war/high_school_demo.py --duty N   (ARMS AND PULLS IMMEDIATELY; Stop = Ctrl+C = disarm)
  race    ros2 launch robot_bringup race_car.launch.py course_length_m:=L speed_fraction:=F (disarmed, idle),
          then GO runs johnny/race/race_go.py and answers its "car staged?" question with yes.
          Same commands as James's 2026-12-03 runs (race_20261203_14*.json).
  event3  (2026-12-08) car.launch.py (LiDAR safety ON) + game_car.launch.py (start heading, beeper live) +
          events_car.launch.py (role, block mirror, Evader profile, controller simple|mppi), then
          johnny/event3/game_go.py --check waits until every node/topic is up and prints READY. Car must sit on its
          start pose at Start (the EKF starts at zero there). GO (at the referee signal) = game_go.py --go:
          arm + /game/start, prints the game; Stop = Ctrl+C = /game/reset + disarm, then the stack goes down.
  trader  (2026-12-09) Event 4, the J38 stack: car.launch.py surface:=grass safety_creep_mps:=0.10 (or safety:=false, the
          J38 fallback) + game_car.launch.py post_localize:=true (post fits move map->odom; Event 4 needs it) +
          events_car.launch.py role:=trader controller:=simple [trader_block_layout:=<layout>], then game_go.py --check. GO = game_go.py --go as event3.
          J38 (dock with LiDAR safety on, grass) is still pending: the card says so. Hand-typed backup: docs/FRIDAY_RUNBOOK.md.

Safety: stop() sends SIGINT to each program's process group (the programs disarm on Ctrl+C), then SIGTERM /
SIGKILL if they do not exit. The page must keep polling (touch()): no poll for LEASE_S stops the event.
"""
import collections
import json
import math
import os
import signal
import subprocess
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
# Its own statement ('|| exit 1; '), never '&& cmd': in 'setup && a & b & c', && binds tighter than &, so only `a`
# got the workspace and Event 3's game_car / events_car / --check said "package not found" (car, 2026-12-09).
ROS_SETUP = ('source /opt/ros/lyrical/setup.bash && '
             'source "$HOME/ETE-4851-Project/ros2_ws/install/setup.bash" || exit 1; ')
LEASE_S = 3.0
STOP_WAIT_S = 6.0

EVENTS = {
    'teleop': dict(label='Teleop (WASD)', ready=True, settings={}),
    'tug': dict(label='1. Tug of war', ready=True,
                settings={'duty': dict(label='Pull power %', default=100, min=5, max=100)},
                note='Arms and pulls AS SOON AS you press Start, until Stop. Physical rear (rope end) locked, '
                     'front steers to hold the heading at the start.'),
    'race': dict(label='2. Speed race', ready=True, go='GO - race',
                 settings={'course_length_m': dict(label='Course length (m)', default=28.96, min=5, max=60),
                           'speed_fraction': dict(label='Speed fraction', default=0.5,
                                                  choices=[0.25, 0.5, 0.75, 1.0]),
                           # 2026-12-09: Friday Event 2 mode = lane filter (wheels + IMU + both cameras steer to the
                           # lane centre), SHARED_NOTES "Claude C5 worker: Event 2 lane filter in CoppeliaSim"; needs
                           # DAYLIGHT. 'false' = the older heading-hold race (James's 2026-12-03 runs).
                           'lane_filter': dict(label='Lane filter (daylight)', default='true', choices=['true', 'false'])},
                 note='Start brings the race stack up DISARMED (base, lane cameras, race node). Stage the car, '
                      'then GO arms and races (race_go.py, 90 s limit). Stop disarms and shuts it down. '
                      'Lane filter true = Friday mode (J32 checks it in daylight); false = the 12-03 mode.'),
    'event3': dict(label='3. Evader / Hunter', ready=True, go='GO - referee start',
                   settings={'role': dict(label='Role', default='hunter', choices=['hunter', 'evader']),
                             'block_layout': dict(label='Blocks (coin flip)', default='ccw', choices=['ccw', 'cw']),
                             'evader_profile': dict(label='Evader vs', default='typical',
                                                    choices=['typical', 'strong_short', 'strong_tall']),
                             'start_yaw_deg': dict(label='Car faces (deg, 0 = +x east, 90 = north)', default=0,
                                                   min=-180, max=180),
                             'controller': dict(label='Controller', default='simple', choices=['simple', 'mppi']),
                             # 0 = the role's Friday default: Evader 1.5 (its FLEE
                             # speed; CoppeliaSim 10/12 at 1.5 vs 7/12 at 1.2 and 0/12 at 1.0, deploy stays 1.0), Hunter
                             # 1.6 (Johnny 2026-12-10; type 1.2 if J44 fails at 1.6). J31 confirms the Evader's 1.5 on grass; type 1.2 here if J31 only passes 1.2.
                             'max_speed': dict(label='Max speed (m/s, 0 = role default: Evader 1.5, Hunter 1.6)',
                                               default=0, min=0, max=1.6),
                             # 2026-12-09 CoppeliaSim vs the 12 m scripted Evader: Hunter 12/12 with a 12 m tracker
                             # (2 points past 8 m) vs 10/12 at 8 m (planner_1209b_hu_trk12 / 1209a_hu). Evader keeps
                             # 8 m (its stationary-minute flee waits for 8 m anyway). Field gate on (no tracks past the 30.48 m field edge;
                             # needs the car at the field centre = map origin). J36 checks it on grass.
                             'hunter_clutter_filter': dict(label='Hunter ground-clutter filter (J30 re-run)', default='false',
                                                           choices=['false', 'true']),
                             'hunter_tracker_m': dict(label='Hunter LiDAR tracker reach (m)', default=12,
                                                      choices=[8, 12])},
                   note='Car ON ITS START POSE (origin, facing the heading you enter) before Start: Start brings the '
                        'stack up DISARMED and waits for READY (simple ~15 s, mppi 40+ s). GO at the referee signal '
                        'arms and starts the game. Stop disarms. Evader: the log says which way to face the car.'),
    'trader': dict(label='4. Trader (J38 pending)', ready=True, go='GO - referee start',
                   settings={'start_x': dict(label='Start pose x (m): confirm with Johnny', default=0.0, min=-15.24, max=15.24),
                             'start_y': dict(label='Start pose y (m): confirm with Johnny', default=0.0, min=-15.24, max=15.24),
                             'start_yaw_deg': dict(label='Start pose heading (deg, 0 = +x east): confirm with Johnny',
                                                   default=0, min=-180, max=180),
                             # J38 (TASKS): (1) creep passes the dock with the LiDAR reflex on; (2) only if it fails,
                             # safety off (no reflex: a marshal watches the back wall).
                             'safety': dict(label='LiDAR safety (J38 pending)', default='creep', choices=['creep', 'off']),
                             # config/event4_blocks.json layouts ('proposal' = the docs/RULES_CHANGES.md block proposal);
                             # none = the Trader is not told where blocks are (today's car behaviour). Set it to the
                             # organisers' announced layout only if it matches one of these.
                             'blocks': dict(label="Known blocks layout (none unless the organisers' layout matches)",
                                            default='none', choices=['none', 'proposal']),
                             # Crab dodge (pass_planner v5): OFF until the T2 review faults are fixed and the paired
                             # car-clock bench passes (docs/FRIDAY_CARD.md O9); on adds allow_crab + trader_crab_dodge.
                             'crab_dodge': dict(label='Crab dodge (OFF until its bench gate passes)', default='off',
                                                choices=['on', 'off']),
                             # Robot stuck in a post (Johnny: go close, beep, move on): TRADER_BLOCKED_CLOSE=0.1 in front
                             # of the Trader line (trader.py blocked_close + close-early; code default off). off = the
                             # Trader as before (a stuck post is attempted only last, ~234 s: after the 3:00 heat).
                             'stuck_attempt': dict(label='Stuck-post attempt (go close, beep, move on)', default='on',
                                                   choices=['on', 'off']),
                             # Heat clock (Event 4 heat 3:00): TRADER_EXIT_BY=180 in front of the Trader line (trader.py
                             # exit_by; code default off): skip the remaining posts and exit when one more trade would
                             # end after 3:00. off = the Trader docks all 4 posts first (trader2d: exit ~201 s, no finish).
                             'exit_by': dict(label='Exit by 3:00 (skip the rest when one more trade will not fit)',
                                             default='on', choices=['on', 'off'])},
                   note='J38 NOT DONE YET: the dock with LiDAR safety on has not been run on grass. Car ON ITS START POSE '
                        '(the pose you enter; the EKF starts at zero there) before Start: Start brings the stack up DISARMED '
                        'and waits for READY. GO at the referee signal arms and starts the game. Stop disarms. Safety = creep '
                        '(0.10 m/s through the reflex) first; off only if J38 says creep fails. Log: ~/logs/event_trader.log.'),
}


def check_settings(event, data):
    """Validated settings for an event (defaults filled in). Raises ValueError."""
    out = {}
    for key, spec in EVENTS[event]['settings'].items():
        v = data.get(key, spec['default']) if isinstance(data, dict) else spec['default']
        if isinstance(spec['default'], str):
            if v not in spec['choices']:
                raise ValueError(f'{spec["label"]} must be one of {spec["choices"]}')
            out[key] = v
            continue
        if type(v) not in (int, float) or v != v:
            raise ValueError(f'{spec["label"]} must be a number')
        if 'choices' in spec:
            if v not in spec['choices']:
                raise ValueError(f'{spec["label"]} must be one of {spec["choices"]}')
        elif not spec['min'] <= v <= spec['max']:
            raise ValueError(f'{spec["label"]} must be {spec["min"]}..{spec["max"]}')
        out[key] = v
    return out


def commands(event, settings):
    """bash command lines: (main, go). go is None when the event has no GO step."""
    if event == 'tug':
        return (f'exec python3 -u "{REPO}/johnny/tug_of_war/high_school_demo.py" --duty {settings["duty"]:g}', None)
    if event == 'race':
        lane = (' lane_filter:=true finish_odom_extension_m:=0.10 filter_rear_lane_jumps:=true lane_lookahead_per_mps:=1.4'
                if settings.get('lane_filter', 'true') == 'true' else '')   # C5 Friday parameters (lookahead 1.4 = launch default, passed so the log shows it)
        return (ROS_SETUP + 'exec ros2 launch robot_bringup race_car.launch.py '
                f'course_length_m:={settings["course_length_m"]:g} speed_fraction:={settings["speed_fraction"]:g}' + lane,
                ROS_SETUP + f'exec python3 -u "{REPO}/johnny/race/race_go.py" --timeout 90')
    if event == 'event3':
        max_speed = settings['max_speed'] or (1.5 if settings['role'] == 'evader' else 1.6)
        launches = [
            'ros2 launch robot_bringup car.launch.py surface:=grass',
            f'ros2 launch robot_bringup game_car.launch.py start_yaw:={math.radians(settings["start_yaw_deg"]):.4f} '
            'beeper_dry_run:=false'
            + (' tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24'
               if settings['role'] == 'hunter' and settings.get('hunter_tracker_m', 8) == 12 else '')
            + (' tracker_clutter_filter:=true'
               if settings['role'] == 'hunter' and settings.get('hunter_clutter_filter') == 'true' else ''),
            f'ros2 launch robot_navigation events_car.launch.py role:={settings["role"]} '
            f'block_layout:={settings["block_layout"]} controller:={settings["controller"]} '
            f'max_speed:={max_speed:g}'
            + (f' evader_profile:={settings["evader_profile"]}' if settings['role'] == 'evader' else '')]
        check = f'python3 -u "{REPO}/johnny/event3/game_go.py" --check --wait 150'
        return (ROS_SETUP + ' & '.join(launches) + f' & sleep 3; {check}; wait',
                ROS_SETUP + f'exec python3 -u "{REPO}/johnny/event3/game_go.py" --go')
    if event == 'trader':
        creep = ' safety_creep_mps:=0.10' if settings['safety'] == 'creep' else ' safety:=false'
        crab = settings['crab_dodge'] == 'on'
        launches = [
            'ros2 launch robot_bringup car.launch.py surface:=grass' + creep + (' allow_crab:=true' if crab else ''),
            f'ros2 launch robot_bringup game_car.launch.py start_x:={settings["start_x"]:.1f} '
            f'start_y:={settings["start_y"]:.1f} start_yaw:={math.radians(settings["start_yaw_deg"]):.4f} '
            'post_localize:=true beeper_dry_run:=false',
            ('TRADER_EXIT_BY=180 ' if settings['exit_by'] == 'on' else '')
            + ('TRADER_BLOCKED_CLOSE=0.1 ' if settings['stuck_attempt'] == 'on' else '')
            + 'ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple'
            + (f' trader_block_layout:={settings["blocks"]}' if settings['blocks'] != 'none' else '')
            + (' trader_crab_dodge:=true' if crab else '')]
        check = f'python3 -u "{REPO}/johnny/event3/game_go.py" --check --wait 150'
        return (ROS_SETUP + ' & '.join(launches) + f' & sleep 3; {check}; wait',
                ROS_SETUP + f'exec python3 -u "{REPO}/johnny/event3/game_go.py" --go --max-s 190')   # 3:00 heat + 10 s (Johnny 2026-12-10)
    raise ValueError('No program for ' + event)


class Proc:
    """One program in its own process group; output kept in a shared line buffer."""

    def __init__(self, name, cmd, lines, log, popen, stdin_text=None):
        self.name = name
        self.p = popen(['bash', '-c', cmd], stdin=subprocess.PIPE if stdin_text else subprocess.DEVNULL,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
        if stdin_text:
            try:
                self.p.stdin.write(stdin_text.encode())
                self.p.stdin.flush()
            except OSError:
                pass
        self.lines, self.log = lines, log
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        part = b''
        for chunk in iter(lambda: self.p.stdout.read1(4096) if hasattr(self.p.stdout, 'read1')
                          else self.p.stdout.read(4096), b''):
            part += chunk
            *done, part = part.replace(b'\r', b'\n').split(b'\n')
            for raw in done:
                self._add(raw)
        if part:
            self._add(part)

    def _add(self, raw):
        text = raw.decode('utf-8', 'replace').rstrip()
        if not text:
            return
        self.lines.append(f'[{self.name}] {text}')
        if self.log:
            try:
                self.log.write(text + '\n')
                self.log.flush()
            except (OSError, ValueError):
                pass

    def running(self):
        return self.p.poll() is None

    def signal(self, sig):
        try:
            os.killpg(self.p.pid, sig)
        except (ProcessLookupError, PermissionError, OSError):
            pass

    def stop(self, wait_s=STOP_WAIT_S, clock=time.monotonic, sleep=time.sleep):
        for sig, wait in ((signal.SIGINT, wait_s), (signal.SIGTERM, 2.0), (getattr(signal, 'SIGKILL', signal.SIGTERM), 1.0)):
            if not self.running():
                break
            self.signal(sig)
            end = clock() + wait
            while self.running() and clock() < end:
                sleep(0.05)
        return self.p.poll()


class EventRunner:
    def __init__(self, release_port, reopen_port, popen=subprocess.Popen, log_dir=None, demo=False,
                 clock=time.monotonic, status_file=None):
        self.release_port, self.reopen_port = release_port, reopen_port
        self.popen, self.clock, self.demo = popen, clock, demo
        self.log_dir = Path(log_dir or Path.home() / 'logs')
        self.status_file = Path(status_file or Path.home() / 'tug_status.json')
        self.lock = threading.RLock()
        self.event, self.settings, self.phase = 'teleop', {}, 'idle'
        self.main = self.go_proc = None
        self.lines = collections.deque(maxlen=200)
        self.message = ''
        self.last_touch = clock()
        self.log = None
        self.started_at = None
        threading.Thread(target=self._watch, daemon=True).start()

    # ---- page lease ----
    def touch(self):
        self.last_touch = self.clock()

    # ---- actions ----
    def start(self, event, data=None):
        with self.lock:
            if event not in EVENTS or event == 'teleop':
                raise ValueError('Unknown event')
            if self.demo:
                raise ValueError('Events are off in --demo mode (simulated board)')
            if not EVENTS[event]['ready']:
                raise ValueError(EVENTS[event].get('reason', 'Not ready'))
            if self.phase != 'idle':
                raise ValueError(f'{EVENTS[self.event]["label"]} is still running: Stop it first')
            settings = check_settings(event, data or {})
            main_cmd, _ = commands(event, settings)
            self.release_port()
            self.log_dir.mkdir(parents=True, exist_ok=True)
            self.log = open(self.log_dir / f'event_{event}.log', 'a')
            self.log.write(time.strftime('\n==== %Y-%m-%d %H:%M:%S start ') + json.dumps(settings) + '\n')
            if event == 'tug':
                try:
                    self.status_file.unlink()
                except OSError:
                    pass
            self.lines.clear()
            self.event, self.settings, self.started_at = event, settings, time.time()
            self.touch()
            try:
                self.main = Proc(event, main_cmd, self.lines, self.log, self.popen)
            except Exception:
                self.event, self.settings = 'teleop', {}
                self.reopen_port()
                raise
            self.phase = 'running' if event == 'tug' else 'ready'
            self.message = 'Started ' + EVENTS[event]['label']

    def go(self):
        with self.lock:
            if (not EVENTS[self.event].get('go') or self.phase != 'ready' or not self.main
                    or not self.main.running()):
                raise ValueError('GO is for the speed race / Events 3-4 once its stack is up (and not already running)')
            _, go_cmd = commands(self.event, self.settings)
            self.touch()
            if self.event == 'race':
                self.go_proc = Proc('race_go', go_cmd, self.lines, self.log, self.popen, stdin_text='y\n')
                self.message = 'GO sent: race_go.py arms and starts the race'
            else:
                self.go_proc = Proc('game_go', go_cmd, self.lines, self.log, self.popen)
                self.message = 'GO sent: game_go.py arms and starts the game'
            self.phase = 'racing'

    def stop(self, reason='Stop pressed'):
        with self.lock:
            if self.phase in ('idle', 'stopping'):
                return
            self.phase = 'stopping'
            procs = [p for p in (self.go_proc, self.main) if p]
        for p in procs:          # race_go first (disarms), then the launch
            try:
                p.stop()
            except Exception as exc:   # never leave the port unreturned
                self.lines.append(f'[dashboard] could not stop {p.name}: {exc}')
        with self.lock:
            self.lines.append(f'[dashboard] stopped: {reason}')
            if self.log:
                self.log.write(f'==== stopped: {reason}\n')
                self.log.close()
                self.log = None
            label = EVENTS[self.event]['label']
            self.main = self.go_proc = None
            self.event, self.settings, self.phase = 'teleop', {}, 'idle'
            self.message = f'{label} stopped ({reason}). Teleop back.'
        self.reopen_port()

    # ---- background watch: lease, programs that exit by themselves ----
    def _watch(self):
        while True:
            time.sleep(0.2)
            reason = None
            with self.lock:
                if self.phase in ('running', 'ready', 'racing'):
                    if self.clock() - self.last_touch > LEASE_S:
                        reason = f'page not seen for {LEASE_S:.0f} s'
                    elif self.main and not self.main.running():
                        reason = f'{self.event} program exited (code {self.main.p.returncode})'
                    elif self.phase == 'racing' and self.go_proc and not self.go_proc.running():
                        self.phase = 'ready'
                        self.message = ('Race finished (race_go.py exited). GO again or Stop.' if self.event == 'race'
                                        else 'Game over (game_go.py exited, car disarmed). Stop, re-place, Start again.')
            if reason:
                self.stop(reason)

    def snapshot(self):
        with self.lock:
            snap = dict(event=self.event, phase=self.phase, settings=self.settings, message=self.message,
                        lines=list(self.lines)[-60:], started_at=self.started_at, demo=self.demo,
                        events={k: dict(label=v['label'], ready=v['ready'] and not self.demo,
                                        reason=('Off in --demo mode' if self.demo and k != 'teleop'
                                                else v.get('reason', '')),
                                        note=v.get('note', ''), settings=v['settings'], go=v.get('go', ''))
                                for k, v in EVENTS.items()})
        return snap
