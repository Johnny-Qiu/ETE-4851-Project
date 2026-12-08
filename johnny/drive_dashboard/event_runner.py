"""Event programs started and stopped from the dashboard page (johnny/dev).

The dashboard's WASD bridge holds the Nucleo serial port. Starting an event releases it (the bridge disarms and
closes the port), runs the event's own program(s), and reopens the bridge when the event stops.

  tug     johnny/tug_of_war/high_school_demo.py --duty N   (ARMS AND PULLS IMMEDIATELY; Stop = Ctrl+C = disarm)
  race    ros2 launch robot_bringup race_car.launch.py course_length_m:=L speed_fraction:=F (disarmed, idle),
          then GO runs johnny/race/race_go.py and answers its "car staged?" question with yes.
          Same commands as James's 2026-12-03 runs (race_20261203_14*.json).
  event3 / trader: listed, not startable: no real-car launch yet (game_car.launch.py: Nav2 + event_runner still
          need a wall-clock mode).

Safety: stop() sends SIGINT to each program's process group (the programs disarm on Ctrl+C), then SIGTERM /
SIGKILL if they do not exit. The page must keep polling (touch()): no poll for LEASE_S stops the event.
"""
import collections
import json
import os
import signal
import subprocess
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
ROS_SETUP = ('source /opt/ros/lyrical/setup.bash && '
             'source "$HOME/ETE-4851-Project/ros2_ws/install/setup.bash" && ')
LEASE_S = 3.0
STOP_WAIT_S = 6.0
NOT_ON_CAR = ('Not ready on the car: game_car.launch.py still needs Nav2 + event_runner in a wall-clock mode '
              '(only simulated so far).')

EVENTS = {
    'teleop': dict(label='Teleop (WASD)', ready=True, settings={}),
    'tug': dict(label='1. Tug of war', ready=True,
                settings={'duty': dict(label='Pull power %', default=100, min=5, max=100)},
                note='Arms and pulls AS SOON AS you press Start, until Stop. Physical rear (rope end) locked, '
                     'front steers to hold the heading at the start.'),
    'race': dict(label='2. Speed race', ready=True,
                 settings={'course_length_m': dict(label='Course length (m)', default=28.96, min=5, max=60),
                           'speed_fraction': dict(label='Speed fraction', default=0.5,
                                                  choices=[0.25, 0.5, 0.75, 1.0])},
                 note='Start brings the race stack up DISARMED (base, lane cameras, race node). Stage the car, '
                      'then GO arms and races (race_go.py, 90 s limit). Stop disarms and shuts it down.'),
    'event3': dict(label='3. Evader / Hunter', ready=False, reason=NOT_ON_CAR, settings={}),
    'trader': dict(label='4. Trader', ready=False, reason=NOT_ON_CAR, settings={}),
}


def check_settings(event, data):
    """Validated settings for an event (defaults filled in). Raises ValueError."""
    out = {}
    for key, spec in EVENTS[event]['settings'].items():
        v = data.get(key, spec['default']) if isinstance(data, dict) else spec['default']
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
        return (ROS_SETUP + 'exec ros2 launch robot_bringup race_car.launch.py '
                f'course_length_m:={settings["course_length_m"]:g} speed_fraction:={settings["speed_fraction"]:g}',
                ROS_SETUP + f'exec python3 -u "{REPO}/johnny/race/race_go.py" --timeout 90')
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
                raise ValueError(EVENTS[event]['reason'])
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
            if self.event != 'race' or self.phase != 'ready' or not self.main or not self.main.running():
                raise ValueError('GO is for the speed race once its stack is up (and not already racing)')
            _, go_cmd = commands('race', self.settings)
            self.touch()
            self.go_proc = Proc('race_go', go_cmd, self.lines, self.log, self.popen, stdin_text='y\n')
            self.phase = 'racing'
            self.message = 'GO sent: race_go.py arms and starts the race'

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
                        self.message = 'Race finished (race_go.py exited). GO again or Stop.'
            if reason:
                self.stop(reason)

    def snapshot(self):
        with self.lock:
            snap = dict(event=self.event, phase=self.phase, settings=self.settings, message=self.message,
                        lines=list(self.lines)[-60:], started_at=self.started_at, demo=self.demo,
                        events={k: dict(label=v['label'], ready=v['ready'] and not self.demo,
                                        reason=('Off in --demo mode' if self.demo and k != 'teleop'
                                                else v.get('reason', '')),
                                        note=v.get('note', ''), settings=v['settings'])
                                for k, v in EVENTS.items()})
        return snap
