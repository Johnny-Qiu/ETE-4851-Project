#!/usr/bin/env python3
"""HIGH SCHOOL DEMO: tug.py with the settings used in the 2026-12-03 practice runs as defaults.

Defaults: starts pulling at 100 % as soon as the board arms (no countdown, no Enter) and keeps pulling until
Ctrl+C, heading hold on, the PHYSICAL FRONT (LiDAR end) steers and the PHYSICAL REAR (non-LiDAR end, where the rope
is) is LOCKED: the rope interferes with the rear steering (Johnny 2026-12-07). Board names are the OLD orientation
(drive_setup.json _s1_notes): board 'front' servo S1 / front_center_us = physical REAR axle, board 'rear' S2 /
rear_center_us = physical FRONT. So --steer-mode rear (board name) = physical front steers, physical rear locked.
Confirmed on the car 2026-12-07: in board 'front' mode S1 moved and the physical front did not turn. --duration N stops after N s;
--countdown N waits N s first (the board disarms during a countdown and is re-armed at the pull; harmless).
Same program as tug.py otherwise; every option can still be overridden.

    bash ~/ETE-4851-Project/johnny/stop_all.sh                  # the dashboard must not hold the serial port
    python3 ~/ETE-4851-Project/johnny/tug_of_war/high_school_demo.py   # arms and pulls straight away until Ctrl+C
    python3 high_school_demo.py --duty 50                       # gentler demo; --help for all options
    python3 high_school_demo.py --check                         # board + IMU status only, never arms
    python3 high_school_demo.py --trim                          # centre the servos (motors off), saves to config

Trim (wheels up is easiest): arms with the motors at 0 and holds both servos at their centre values. Type letters
then Enter: a / d = PHYSICAL REAR (locked, rope end) -5 / +5 us, j / l = physical front -5 / +5 us (repeat, e.g. 'aaa'
= -15). s = save to johnny/config/drive_setup.json and quit, q = quit without saving. The pull then locks the rear
at the saved value every run.

Dashboard: the demo writes ~/tug_status.json ~10x a second (heading, target, error, throttle, steering). Start the
dashboard with `bash ~/ETE-4851-Project/johnny/start_all.sh --tug` and it shows them WITHOUT opening the serial port
(no drive card in that mode).

Original tug.py description:
    touch ~/tug_stop                                            # stop from another SSH session (or Ctrl+C)

Pull: throttle ramps 0 -> --duty in --ramp s (limits the current surge that browns out servos), then holds.
Heading hold: the heading at the start of the pull is the target; steering = PI on the heading error, limited to
--max-steer-deg. Not speed-based: the car barely moves in a tug.
Steering: FRONT AXLE ONLY by default; the rear servo is held at rear_center_us the whole time it is powered (team
decision, James, 2026-12-03). The mode is re-applied every command because Control.stop() (any disarm or link
fault) resets it to 4ws. --steer-mode 4ws restores both axles, opposite phase.
No encoder stall stop (the 50:1 tug motors have no encoders). If the board disarms mid-pull (command fault or
timeout) it re-arms automatically up to --rearm times. Stops: --duration, ~/tug_stop, Ctrl+C, SIGTERM.
Log: ~/test_logs/tug_<time>.csv (fsync every second).
"""
import argparse
import csv
import json
import math
import os
import signal
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'ros2_ws/src/robot_hardware'))
from robot_hardware.drive_model import DriveModel  # noqa: E402
from robot_hardware.heading_hold import angle_diff  # noqa: E402
from robot_hardware.odometry import compass_to_yaw  # noqa: E402
from robot_hardware.protocol import Control  # noqa: E402

CONFIG = REPO / 'johnny/config'
STOP_FILE = Path.home() / 'tug_stop'
STATUS_FILE = Path.home() / 'tug_status.json'   # read by drive_dashboard.py --tug
STATUS_PERIOD_S = 0.1
STEER_TEXT = {'front': "board 'front' mode: physical REAR steers, physical FRONT locked",
              'rear': 'physical FRONT (LiDAR end) steers, physical REAR (rope end) LOCKED',
              '4ws': 'both axles'}
TRIM_KEYS = {'a': ('rear', -5), 'd': ('rear', 5), 'j': ('front', -5), 'l': ('front', 5)}  # physical axles


class TugController:
    """Pure logic: given time and heading, returns (throttle fraction, steering -1..1). Testable without hardware."""

    def __init__(self, model, duty=1.0, ramp_s=0.3, kp=0.8, ki=0.3, max_steer_deg=8.0, direction=1,
                 hold=True, integral_limit=0.35):
        self.model, self.duty, self.ramp_s = model, duty, ramp_s
        self.kp, self.ki, self.max_delta = kp, ki, math.radians(max_steer_deg)
        self.direction, self.hold, self.integral_limit = direction, hold, integral_limit
        self.start = None
        self.target = None
        self.integral = 0.0
        self.last_t = None

    def begin(self, t, yaw):
        self.start, self.last_t, self.target, self.integral = t, t, yaw, 0.0

    def step(self, t, yaw):
        dt = max(0.0, t - self.last_t) if self.last_t is not None else 0.0
        self.last_t = t
        ramp = 1.0 if self.ramp_s <= 0 else min(1.0, (t - self.start) / self.ramp_s)
        throttle = self.direction * self.duty * ramp
        if not self.hold or yaw is None or self.target is None:
            return throttle, 0.0, 0.0
        err = angle_diff(self.target, yaw)  # + = we have turned right of the target -> steer left
        self.integral = max(-self.integral_limit, min(self.integral_limit, self.integral + err * dt))
        delta = self.kp * err + self.ki * self.integral
        delta = max(-self.max_delta, min(self.max_delta, delta))
        # Pulling in reverse, the same wheel angle yaws the car the other way.
        return throttle, self.model.steering_for(self.direction * delta), err


def parse(line):
    try:
        return dict(p.split('=', 1) for p in line.split() if '=' in p)
    except ValueError:
        return {}


def write_status(path, status):
    """Atomic replace so the dashboard never reads half a file. Best effort: a full disk never stops the pull."""
    try:
        tmp = path.with_name(path.name + '.tmp')
        tmp.write_text(json.dumps(status))
        os.replace(tmp, path)
    except OSError:
        pass


def run(args, port, clock=time.monotonic, sleep=time.sleep, wait_for_go=None, log_dir=None, status_path=STATUS_FILE):
    geometry = json.loads((CONFIG / 'robot_geometry.json').read_text())
    setup = json.loads((CONFIG / 'drive_setup.json').read_text())
    model = DriveModel(geometry, setup)
    c = Control()
    c.settings.update(motor1=setup['motor1'], motor2=setup['motor2'], front=setup['front'], rear=setup['rear'],
                      travel=int(setup['travel_us']), front_center=int(setup['front_center_us']),
                      rear_center=int(setup['rear_center_us']))
    tug = TugController(model, duty=args.duty / 100, ramp_s=args.ramp, kp=args.kp, ki=args.ki,
                        max_steer_deg=args.max_steer_deg, direction=-1 if args.reverse else 1, hold=not args.no_hold)
    stop = {'why': None}
    log_dir = Path(log_dir or Path.home() / 'test_logs')
    log_dir.mkdir(parents=True, exist_ok=True)
    path = log_dir / time.strftime('tug_%Y%m%d_%H%M%S.csv')
    f = open(path, 'w', newline='')
    w = csv.writer(f)
    w.writerow(['t', 'phase', 'throttle', 'steering', 'heading_err_deg', 'H', 'CAL', 'ARM', 'S1', 'S2', 'CMDERR', 'rearms'])
    buf = bytearray()
    fields, yaw = {}, None
    phase, rearms, t0, n = 'wait_disarmed', 0, clock(), 0
    period = 1.0 / float(geometry['command_rate_hz'])
    next_tx = clock()
    pull_end = None
    target_h = None          # compass heading (deg) held during the pull
    next_status = clock()
    status_path = Path(status_path) if status_path else None
    if STOP_FILE.exists():
        STOP_FILE.unlink()
    try:
        while True:
            now = clock()
            buf += port.read(4096)
            *lines, rest = bytes(buf).split(b'\n')
            buf = bytearray(rest)
            for raw in lines:
                line = raw.decode('ascii', 'ignore').strip()
                try:
                    c.receive(line, now)
                except RuntimeError as exc:
                    stop['why'] = str(exc)
                if line.startswith('H=') and ' CMDERR=' in line:
                    fields = parse(line)
                    if fields.get('VALID') == '1' and fields.get('ERR') == '000' and 'H' in fields:
                        try:
                            yaw = compass_to_yaw(float(fields['H']))
                        except ValueError:  # damaged serial line (two lines run together): keep last heading
                            pass
            if c.check_link(now) and phase in ('pull', 'arming'):
                phase = 'rearm' if phase == 'pull' else 'wait_disarmed'
            if phase == 'pull' and c.state == 'disarmed':   # board disarmed itself (fault / timeout)
                phase = 'rearm'
            if STOP_FILE.exists():
                stop['why'] = stop['why'] or 'stop file'
            if pull_end is not None and now >= pull_end:
                stop['why'] = stop['why'] or 'duration reached'
            if stop['why']:
                break
            throttle = steering = err = 0.0
            if phase == 'wait_disarmed':
                if c.confirmed_disarmed and c.last_telemetry is not None:
                    try:
                        c.request_arm(now)
                        phase = 'arming'
                    except ValueError as exc:
                        stop['why'] = f'cannot arm: {exc}'
            elif phase == 'arming' and c.state == 'armed':
                phase = 'ready'
                print(f'ARMED. Heading {fields.get("H")} deg, CAL {fields.get("CAL")}. ', end='', flush=True)
                if wait_for_go is not None:
                    wait_for_go()
                elif args.countdown > 0:
                    print(f'Pulling in {args.countdown} s...', flush=True)
                    for k in range(int(args.countdown), 0, -1):
                        print(k, flush=True)
                        sleep(1)
                elif args.countdown < 0:
                    input('Press Enter to PULL (Ctrl+C to abort) ')
                # countdown 0 (demo default): pull straight away
                now = clock()
                tug.begin(now, yaw)
                try:
                    target_h = float(fields['H']) if yaw is not None else None
                except (KeyError, ValueError):
                    target_h = None
                pull_end = now + args.duration if args.duration > 0 else None   # 0 = until Ctrl+C
                phase = 'pull'
                how_long = f'for up to {args.duration:.0f} s' if args.duration > 0 else 'until Ctrl+C'
                print(f'PULL {args.duty:.0f} % {how_long}; hold heading '
                      f'{"off" if args.no_hold else "on"}; steering '
                      f'{STEER_TEXT[args.steer_mode]} (centres S1 {c.settings["front_center"]} / '
                      f'S2 {c.settings["rear_center"]} us). '
                      f'Stop: Ctrl+C or touch ~/tug_stop', flush=True)
            elif phase == 'rearm':
                if c.state == 'armed':
                    phase = 'pull'
                elif c.state == 'disarmed' and c.confirmed_disarmed and rearms < args.rearm:
                    try:
                        c.request_arm(now)
                    except ValueError:
                        pass
                    rearms += 1
                    print(f'board disarmed mid-pull ({c.last_line[-40:]}); re-arm {rearms}/{args.rearm}', flush=True)
                elif c.state == 'disarmed' and rearms >= args.rearm and c.confirmed_disarmed:
                    stop['why'] = 'board kept disarming'
            if phase == 'pull' and c.state == 'armed':
                throttle, steering, err = tug.step(now, yaw)
                c.drive(round(throttle * 100, 1))
                c.set_steer_mode(args.steer_mode)   # every frame: Control.stop() on a fault resets it to 4ws
                c.steer(steering)
            if now >= next_tx:
                port.write(c.next_frame())
                next_tx = max(next_tx + period, now)
                w.writerow([f'{now - t0:.3f}', phase, round(throttle, 3), round(steering, 3),
                            round(math.degrees(err), 2), fields.get('H'), fields.get('CAL'), fields.get('ARM'),
                            fields.get('S1'), fields.get('S2'), fields.get('CMDERR'), rearms])
                n += 1
                if status_path is not None and now >= next_status:
                    next_status = now + STATUS_PERIOD_S
                    write_status(status_path, dict(
                        wall=time.time(), phase=phase, fields=fields, target_h=target_h,
                        err_deg=round(math.degrees(err), 2), throttle=round(throttle, 3),
                        steering=round(steering, 3), duty=args.duty, steer_mode=args.steer_mode,
                        hold=not args.no_hold, rearms=rearms, log=str(path)))
                if n % 25 == 0:
                    f.flush()
                    os.fsync(f.fileno())
            sleep(0.002)
    except KeyboardInterrupt:
        stop['why'] = 'Ctrl+C'
    finally:
        c.stop()
        for _ in range(3):
            try:
                port.write(c.next_frame())
            except Exception:
                break
            sleep(period)
        f.flush()
        os.fsync(f.fileno())
        f.close()
        if status_path is not None:
            write_status(status_path, dict(wall=time.time(), phase='stopped', stopped=stop['why'], fields=fields,
                                           target_h=target_h, err_deg=0.0, throttle=0.0, steering=0.0,
                                           duty=args.duty, steer_mode=args.steer_mode, hold=not args.no_hold,
                                           rearms=rearms, log=str(path)))
        print(f'STOPPED ({stop["why"]}). Disarmed. Log: {path}', flush=True)
    return stop['why'], path


def center_keys(setup):
    """Physical axle -> Control settings key. s1_axle tells which physical axle board servo S1 ('front') turns."""
    if setup.get('s1_axle', 'front') == 'rear':
        return {'rear': 'front_center', 'front': 'rear_center'}
    return {'front': 'front_center', 'rear': 'rear_center'}


def save_centers(config_path, front_center, rear_center):
    """Change only the two numbers so the rest of drive_setup.json (notes, order) stays as it is."""
    import re
    text = Path(config_path).read_text()
    text = re.sub(r'"front_center_us": *\d+', f'"front_center_us": {int(front_center)}', text)
    text = re.sub(r'"rear_center_us": *\d+', f'"rear_center_us": {int(rear_center)}', text)
    json.loads(text)
    Path(config_path).write_text(text)


def stdin_line():
    """Non-blocking: a typed line, or None. Frames must keep flowing (250 ms board timeout) while we wait."""
    import select
    if select.select([sys.stdin], [], [], 0)[0]:
        line = sys.stdin.readline()
        return line if line else 'q'
    return None


def trim(port, clock=time.monotonic, sleep=time.sleep, read_line=stdin_line, config_path=None, out=print):
    """Hold both servos at centre (motors 0) and nudge the centres. Returns the saved (front_us, rear_us) or None."""
    config_path = Path(config_path or CONFIG / 'drive_setup.json')
    setup = json.loads(config_path.read_text())
    geometry = json.loads((CONFIG / 'robot_geometry.json').read_text())
    keys = center_keys(setup)
    c = Control()
    c.settings.update(motor1=setup['motor1'], motor2=setup['motor2'], front=setup['front'], rear=setup['rear'],
                      travel=int(setup['travel_us']), front_center=int(setup['front_center_us']),
                      rear_center=int(setup['rear_center_us']))
    period = 1.0 / float(geometry['command_rate_hz'])
    buf, next_tx, phase, saved, done = bytearray(), clock(), 'wait_disarmed', None, False

    def show():
        out(f"rear (rope end, locked in the pull) {c.settings[keys['rear']]} us   "
            f"front (LiDAR end) {c.settings[keys['front']]} us   "
            f"[a/d rear -/+5, j/l front -/+5, s save, q quit]", flush=True)
    out('TRIM: motors stay at 0. Arming to hold the servos...', flush=True)
    try:
        while not done:
            now = clock()
            buf += port.read(4096)
            *lines, rest = bytes(buf).split(b'\n')
            buf = bytearray(rest)
            for raw in lines:
                try:
                    c.receive(raw.decode('ascii', 'ignore').strip(), now)
                except RuntimeError:
                    pass
            c.check_link(now)
            if c.state == 'disarmed' and c.confirmed_disarmed and c.last_telemetry is not None:
                try:
                    c.request_arm(now)
                    phase = 'arming'
                except ValueError:
                    pass
            elif c.state == 'armed':
                if phase != 'armed':
                    phase = 'armed'
                    show()
                c.drive(0)
                c.set_steer_mode('4ws')
                c.steer(0)
                line = read_line()
                if line is not None:
                    for ch in line.strip().lower():
                        if ch in TRIM_KEYS:
                            axle, du = TRIM_KEYS[ch]
                            k = keys[axle]
                            c.settings[k] = max(1000, min(2000, c.settings[k] + du))
                        elif ch == 's':
                            saved = (c.settings['front_center'], c.settings['rear_center'])
                            save_centers(config_path, *saved)
                            out(f'SAVED to {config_path}: front_center_us {saved[0]}, rear_center_us {saved[1]}',
                                flush=True)
                            done = True
                        elif ch == 'q':
                            done = True
                    if not done:
                        show()
            if now >= next_tx:
                port.write(c.next_frame())
                next_tx = max(next_tx + period, now)
            sleep(0.002)
    except KeyboardInterrupt:
        pass
    finally:
        c.stop()
        for _ in range(3):
            try:
                port.write(c.next_frame())
            except Exception:
                break
            sleep(period)
        out('Trim ' + ('saved' if saved else 'NOT saved') + '. Disarmed.', flush=True)
    return saved


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--duty', type=float, default=100.0, help='pull throttle %% (default 100)')
    ap.add_argument('--ramp', type=float, default=0.3, help='seconds from 0 to --duty')
    ap.add_argument('--duration', type=float, default=0.0,
                    help='auto stop after this many seconds of pulling (demo default 0 = run until Ctrl+C)')
    ap.add_argument('--countdown', type=float, default=0.0,
                    help='start N s after arming (demo default 0 = start immediately; -1 = wait for Enter)')
    ap.add_argument('--reverse', action='store_true', help='pull by driving backwards (rope on the front)')
    ap.add_argument('--no-hold', action='store_true', help='steering stays centred')
    ap.add_argument('--steer-mode', choices=('front', 'rear', '4ws'), default='rear',
                    help='BOARD names (old orientation). rear (demo default): board S2 steers = PHYSICAL FRONT (LiDAR '
                         'end); board S1 = PHYSICAL REAR held at front_center_us (locked for the rope). front: the '
                         'opposite. 4ws: both axles')
    ap.add_argument('--kp', type=float, default=0.8, help='steering rad per rad of heading error')
    ap.add_argument('--ki', type=float, default=0.3)
    ap.add_argument('--max-steer-deg', type=float, default=8.0, help='max axle angle for corrections (lock 15.84)')
    ap.add_argument('--rearm', type=int, default=5, help='automatic re-arms allowed if the board disarms')
    ap.add_argument('--check', action='store_true', help='connect, print 3 s of board/IMU status, never arm')
    ap.add_argument('--trim', action='store_true',
                    help='centre the servos with the motors at 0 (a/d rear, j/l front, s save); never pulls')
    return ap


def main(argv=None):
    ap = build_parser()
    args = ap.parse_args(argv)
    if not 0 < args.duty <= 100:
        ap.error('--duty must be in (0, 100]')
    setup = json.loads((CONFIG / 'drive_setup.json').read_text())
    import serial
    port = serial.Serial(setup['serial_port'], 115200, timeout=0, write_timeout=0.1, exclusive=True)
    port.reset_input_buffer()
    if args.check:
        end, last = time.monotonic() + 3.0, ''
        while time.monotonic() < end:
            for raw in port.read(4096).split(b'\n'):
                line = raw.decode('ascii', 'ignore').strip()
                if line.startswith('H=') and ' CMDERR=' in line:
                    last = line
            time.sleep(0.05)
        f = parse(last)
        print('board:', {k: f.get(k) for k in ('FW', 'DRIVE', 'ARM', 'CMDERR', 'H', 'CAL', 'VALID', 'ERR')} if f else
              'NO TELEMETRY (Nucleo USB? dashboard still running?)')
        return 0 if f.get('FW') == '9' and f.get('CMDERR') == '000' else 1
    if args.trim:
        return 0 if trim(port) else 1
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    why, _ = run(args, port)
    return 0 if why in ('duration reached', 'stop file', 'Ctrl+C') else 1


if __name__ == '__main__':
    sys.exit(main())
