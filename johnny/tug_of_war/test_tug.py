"""Tug-of-war program against a simulated FW9 board (protocol v5 frames in, telemetry lines out). No hardware.
Run: python test_tug.py"""
import argparse
import json
import math
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tug  # noqa: E402
import high_school_demo  # noqa: E402

FRAME = struct.Struct('<2sBBIIhhHHH')
REAR_CENTER = int(json.loads((tug.CONFIG / 'drive_setup.json').read_text())['rear_center_us'])
FRONT_CENTER = int(json.loads((tug.CONFIG / 'drive_setup.json').read_text())['front_center_us'])


class FakeBoard:
    """Answers protocol v5 frames like FW9: op 0 disarm, 1 arm, 2 drive; telemetry every 40 ms of fake time.
    heading(t) gives H (deg, clockwise +). fault_at: fake time at which the board disarms itself once."""

    def __init__(self, clock, heading, fault_at=None, glitch_at=()):
        self.clock, self.heading, self.fault_at = clock, heading, fault_at
        self.glitch_at = list(glitch_at)  # fake times at which a line arrives glued to a truncated one
        self.armed, self.duties, self.pulses, self.next_line = False, (0, 0), (0, 0), 0.0
        self.max_duty, self.steer_log, self.frames = 0.0, [], 0

    def write(self, b):
        self.frames += 1
        _, ver, op, session, seq, d1, d2, p1, p2, ttl = FRAME.unpack(b[:22])
        if op == 0:
            self.armed, self.duties, self.pulses = False, (0, 0), (0, 0)
        elif op == 1:
            self.armed, self.pulses = True, (p1, p2)
        elif op == 2 and self.armed:
            self.duties, self.pulses = (d1 / 10, d2 / 10), (p1, p2)
            self.max_duty = max(self.max_duty, abs(d1 / 10))
            self.steer_log.append((self.clock.t, p1, p2))
        if self.fault_at is not None and self.clock.t >= self.fault_at and self.armed:
            self.armed, self.fault_at = False, None

    def read(self, n):
        out = b''
        while self.clock.t >= self.next_line:
            h = self.heading(self.next_line) % 360
            if self.glitch_at and self.next_line >= self.glitch_at[0]:
                self.glitch_at.pop(0)
                out += b'H=+3'  # seen on the car 2026-12-03: 'H=+3H=+328.6 ...' crashed float()
            out += (f'H=+{h:05.1f} R=+000.0 P=-006.0 CAL=0/3/3/2 VALID=1 ERR=000 DRIVE=1 FW=9 '
                    f'S1={self.pulses[0]:04d} S2={self.pulses[1]:04d} E1=00000 E2=00000 ARM={int(self.armed)} '
                    f'D1={self.duties[0]:+06.1f} D2={self.duties[1]:+06.1f} CMDERR=000\n').encode()
            self.next_line += 0.04
        return out


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += max(s, 0.001)


def args(**kw):
    a = argparse.Namespace(duty=100.0, ramp=0.3, duration=3.0, countdown=0, reverse=False, no_hold=False,
                           kp=0.8, ki=0.3, max_steer_deg=8.0, rearm=5, steer_mode='front')
    a.__dict__.update(kw)
    return a


def run(heading, **kw):
    clock = Clock()
    board = FakeBoard(clock, heading, kw.pop('fault_at', None), kw.pop('glitch_at', ()))
    with tempfile.TemporaryDirectory() as d:
        why, path = tug.run(args(**kw), board, clock=clock, sleep=clock.sleep, wait_for_go=lambda: None, log_dir=d)
        rows = Path(path).read_text().splitlines()
    return why, board, rows


class Tug(unittest.TestCase):
    def test_full_pull_ramps_to_100_and_stops_disarmed(self):
        why, board, rows = run(lambda t: 90.0)
        self.assertEqual(why, 'duration reached')
        self.assertEqual(board.max_duty, 100.0)
        self.assertFalse(board.armed)                      # ends disarmed
        ramp = [r for r in rows[1:] if ',pull,' in r]
        self.assertLess(float(ramp[0].split(',')[2]), 0.3)  # first pull frame is not yet full throttle

    def test_yawed_right_steers_left_front_only_rear_locked(self):
        # car is pulled round to the RIGHT: compass heading increases 90 -> 100 deg
        why, board, rows = run(lambda t: 90.0 + min(10.0, max(0.0, (t - 0.5) * 20)))
        _, p1, p2 = board.steer_log[-1]
        self.assertLess(p1, 1500)   # front: A side (steering < 0 with steer_left_sign -1, front +1) = left
        self.assertGreaterEqual(p1, 1500 - round(400 * 8 / 15.84) - 1)  # never more than 8 deg
        self.assertTrue(all(q2 == REAR_CENTER for _, _, q2 in board.steer_log))  # rear never moves

    def test_rear_stays_locked_after_fault_rearm(self):
        # Control.stop() on the fault resets the steer mode to 4ws; tug.py must re-apply front-only
        _, board, rows = run(lambda t: 90.0 + min(10.0, max(0.0, (t - 0.5) * 20)), fault_at=1.5, duration=4.0)
        self.assertIn(',rearm,', '\n'.join(rows))
        self.assertTrue([t for t, _, _ in board.steer_log if t > 2.0], 'kept pulling after the re-arm')
        self.assertTrue(all(q2 == REAR_CENTER for _, _, q2 in board.steer_log))
        self.assertTrue(any(q1 != 1500 for _, q1, _ in board.steer_log))  # front did steer

    def test_damaged_heading_line_is_skipped(self):
        # glued line before arming (where it crashed on the car) and again mid-pull
        why, board, rows = run(lambda t: 90.0, glitch_at=[0.0, 1.0])
        self.assertEqual(why, 'duration reached')
        self.assertEqual(board.max_duty, 100.0)
        self.assertFalse(board.armed)

    def test_rear_mode_locks_front(self):
        _, board, _ = run(lambda t: 90.0 + min(10.0, max(0.0, (t - 0.5) * 20)), steer_mode='rear', fault_at=1.5,
                          duration=4.0)
        self.assertTrue(all(q1 == 1500 for _, q1, _ in board.steer_log))  # front never moves (also after re-arm)
        _, _, p2 = board.steer_log[-1]
        self.assertGreater(p2, REAR_CENTER)  # same rear direction as 4ws for this correction

    def test_4ws_mode_steers_rear_opposite_phase(self):
        _, board, _ = run(lambda t: 90.0 + min(10.0, max(0.0, (t - 0.5) * 20)), steer_mode='4ws')
        _, p1, p2 = board.steer_log[-1]
        self.assertLess(p1, 1500)
        self.assertGreater(p2, REAR_CENTER)  # rear opposite phase

    def test_reverse_pull_flips_correction(self):
        _, board, _ = run(lambda t: 90.0 + min(10.0, max(0.0, (t - 0.5) * 20)), reverse=True)
        _, p1, _ = board.steer_log[-1]
        self.assertGreater(p1, 1500)

    def test_no_hold_keeps_centre(self):
        _, board, _ = run(lambda t: 90.0 + 10 * min(1.0, t), no_hold=True)
        self.assertTrue(all(p1 == 1500 for _, p1, _ in board.steer_log))

    def test_rearms_after_board_fault(self):
        why, board, rows = run(lambda t: 90.0, fault_at=1.5, duration=4.0)
        self.assertEqual(why, 'duration reached')
        self.assertIn(',rearm,', '\n'.join(rows))
        late = [t for t, _, _ in board.steer_log if t > 2.0]
        self.assertTrue(late, 'kept pulling after the re-arm')


class DemoDefaults(unittest.TestCase):
    def test_demo_locks_rear_servo_by_default(self):
        a = high_school_demo.build_parser().parse_args([])
        self.assertEqual(a.steer_mode, 'rear')  # board S1 = PHYSICAL rear axle (rope end) held at front_center_us
        a.__dict__.update(duration=3.0)
        clock = Clock()
        board = FakeBoard(clock, lambda t: 90.0 + min(10.0, max(0.0, (t - 0.5) * 20)), fault_at=1.5)
        with tempfile.TemporaryDirectory() as d:
            high_school_demo.run(a, board, clock=clock, sleep=clock.sleep, log_dir=d, status_path=None)
        self.assertTrue(board.steer_log)
        self.assertTrue(all(p1 == FRONT_CENTER for _, p1, _ in board.steer_log))  # S1 = physical rear, locked
        self.assertTrue(any(p2 != REAR_CENTER for _, _, p2 in board.steer_log))   # S2 = physical front corrects


class DemoTrim(unittest.TestCase):
    def test_trim_moves_physical_rear_on_s1_and_saves_only_centres(self):
        clock = Clock()
        board = FakeBoard(clock, lambda t: 90.0)
        typed = iter([None] * 20 + ['aaa\n', None, 'l\n', None, 's\n'])
        with tempfile.TemporaryDirectory() as d:
            cfg = Path(d) / 'drive_setup.json'
            orig = (tug.CONFIG / 'drive_setup.json').read_text()
            cfg.write_text(orig)
            saved = high_school_demo.trim(board, clock=clock, sleep=clock.sleep,
                                          read_line=lambda: next(typed, None), config_path=cfg,
                                          out=lambda *a, **k: None)
            new = json.loads(cfg.read_text())
            changed = [a for a, b in zip(orig.splitlines(), cfg.read_text().splitlines()) if a != b]
        self.assertEqual(saved, (FRONT_CENTER - 15, REAR_CENTER + 5))   # s1_axle rear: S1 = physical rear
        self.assertEqual((new['front_center_us'], new['rear_center_us']), saved)
        self.assertLessEqual(len(changed), 2)                            # notes and order untouched
        self.assertEqual(board.max_duty, 0.0)                            # motors never driven
        self.assertFalse(board.armed)                                    # disarmed at the end


class DemoStatusFile(unittest.TestCase):
    """high_school_demo.py writes ~/tug_status.json for the dashboard (--tug)."""

    def test_status_has_target_heading_and_ends_stopped(self):
        clock, seen = Clock(), []
        board = FakeBoard(clock, lambda t: 90.0 + min(10.0, max(0.0, (t - 0.5) * 20)))
        with tempfile.TemporaryDirectory() as d:
            status = Path(d) / 'tug_status.json'
            orig = high_school_demo.write_status

            def spy(path, st):
                seen.append(st)
                orig(path, st)
            high_school_demo.write_status = spy
            try:
                why, _ = high_school_demo.run(args(duration=2.0), board, clock=clock, sleep=clock.sleep,
                                              log_dir=d, status_path=status)
            finally:
                high_school_demo.write_status = orig
            final = json.loads(status.read_text())
        self.assertEqual(why, 'duration reached')
        pulls = [s for s in seen if s['phase'] == 'pull']
        self.assertGreater(len(pulls), 10)                       # ~10 Hz over 2 s
        self.assertAlmostEqual(pulls[0]['target_h'], 90.0, places=1)
        self.assertGreater(pulls[-1]['err_deg'], 5.0)            # turned right of target
        self.assertEqual(final['phase'], 'stopped')
        self.assertEqual(final['throttle'], 0.0)


if __name__ == '__main__':
    unittest.main()
