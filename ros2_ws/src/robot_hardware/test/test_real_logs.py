"""Replays the 2026-11-30 outdoor recordings (johnny/test_logs) through the base-node odometry."""
import csv
import gzip
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_core as T  # noqa: E402
from robot_hardware.drive_model import DriveModel  # noqa: E402
from robot_hardware.odometry import WheelOdometry, steering_from_pulses  # noqa: E402

LOGS = T.REPO / 'johnny/test_logs/2026-11-30_outdoor'


def replay(name, t0, t1):
    m = DriveModel(T.GEOMETRY_PRE_J40B, T.SETUP_PRE_J40B)   # the 2026-11-30 logs: pre-J40b steering config
    # J2 logs were recorded with the 2026-11-30 wiring (forward = negative counts), not today's drive_setup sign.
    o = WheelOdometry(T.GEOMETRY['encoder_counts_per_meter'], -1)
    with gzip.open(LOGS / f'{name}.csv.gz', 'rt') as f:
        for r in csv.DictReader(f):
            t = float(r['t'])
            if t0 <= t <= t1:
                s = steering_from_pulses(int(r['S1']), int(r['S2']), T.SETUP_PRE_J40B)
                o.update(t, int(r['E1']), int(r['E2']), m.delta_from_steering(s) if s is not None else 0.0, m)
    return o


@unittest.skipUnless(LOGS.exists(), 'test logs not present')
class RealLogs(unittest.TestCase):
    def test_j2_distance_matches_tape(self):
        for (t0, t1), tape in zip([(1700, 1730), (1850, 1880), (1940, 1965)], (4.616, 4.394, 4.877)):
            o = replay('j2_distance', t0, t1)
            self.assertAlmostEqual(o.x, tape, delta=0.005 * tape, msg=(t0, o.x, tape))

    def test_j5_full_speed_and_launch_slip(self):
        o = replay('j5_speed', 717.0, 721.0)  # pavement 100 %
        self.assertAlmostEqual(abs(o.v), 1.67, delta=0.05)


if __name__ == '__main__':
    unittest.main()
