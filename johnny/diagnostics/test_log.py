"""Record every Nucleo telemetry line (25 Hz on FW9) from the running dashboard to one CSV per test run.

    python3 test_log.py --token TOKEN --name j5_pavement_100

Writes ~/test_logs/<name>.csv (never overwrites). Stops on Ctrl-C / SIGTERM, or after --seconds.
Columns cover the J1-J10 tests: encoder counts/rates (distance, speed, stopping), duty and steering
(what was commanded), H/R/P/CAL (IMU heading, noise, north check) and error fields. Read-only.
"""
import argparse
import csv
import json
import os
import signal
import time
import urllib.request
from pathlib import Path

# Import-safe on purpose: pytest (launch_testing plugin) imports every test_*.py while collecting, and this
# hardware script must not parse argv or open files then.
def main():
    p = argparse.ArgumentParser()
    p.add_argument('--dashboard', default='http://127.0.0.1:8006')
    p.add_argument('--token', required=True)
    p.add_argument('--name', required=True, help='run label, e.g. j2_run1')
    p.add_argument('--seconds', type=float, default=1800)
    p.add_argument('--dir', default='~/test_logs')
    a = p.parse_args()

    out = Path(a.dir).expanduser() / (a.name + '.csv')
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        raise SystemExit(f'{out} exists; pick another --name')

    stop = False
    def _stop(*_):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)

    COLS = ['t', 'state', 'keys', 'duty1', 'duty2', 'steering', 'cmd_front', 'cmd_rear', 'travel',
            'E1', 'E2', 'rate1', 'rate2', 'H', 'R', 'P', 'CAL', 'VALID', 'ERR', 'S1', 'S2', 'ARM', 'D1', 'D2', 'CMDERR']
    req = urllib.request.Request(a.dashboard + '/state', headers={'X-Sensor-Token': a.token})
    t0, prev_age, lines, fails = time.monotonic(), None, 0, 0
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(COLS)
        while not stop and time.monotonic() - t0 < a.seconds:
            try:
                s = json.load(urllib.request.urlopen(req, timeout=1))
            except (OSError, ValueError):
                fails += 1
                time.sleep(.2)
                continue
            d = s.get('drive', s)
            age = d.get('age') or 0
            # A new telemetry line arrived when the age of the newest line went down.
            if prev_age is None or age < prev_age:
                fl, enc = d.get('fields', {}), d.get('encoders', {})
                duty, pulses, rates = d.get('duty', [0, 0]), d.get('pulses', [0, 0]), enc.get('rates', [0, 0])
                w.writerow([f'{time.monotonic() - t0 - age:.3f}', d.get('state'), ''.join(d.get('held_keys', [])),
                            *duty, d.get('steering'), *pulses, d.get('settings', {}).get('travel'),
                            fl.get('E1'), fl.get('E2'), *rates] + [fl.get(k) for k in COLS[13:]])
                lines += 1
                if lines % 25 == 0:  # ~1 s; fsync so a power cut (Pi battery) loses at most ~1 s
                    f.flush()
                    os.fsync(f.fileno())
            prev_age = age
            time.sleep(.008)
    print(f'{out}: {lines} lines in {time.monotonic() - t0:.1f} s, {fails} failed polls')


if __name__ == '__main__':
    main()
