"""Read-only telemetry verification. Never sends commands or arms actuators."""
import argparse
import json
from pathlib import Path
import re
import statistics
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parent / 'deps'))
import serial

p = argparse.ArgumentParser()
p.add_argument('--port', default='COM7')
p.add_argument('--seconds', type=float, default=12)
p.add_argument('--output', default='telemetry_after')
p.add_argument('--fw', default='9')
args = p.parse_args()
rows = []
with serial.Serial(args.port, 115200, timeout=0.3) as port:
    port.reset_input_buffer()
    port.readline()  # discard a possible partial line
    deadline = time.perf_counter() + args.seconds
    while time.perf_counter() < deadline:
        data = port.readline()
        stamp = time.perf_counter()
        if not data:
            continue
        line = data.decode('ascii', errors='replace').strip()
        fields = dict(re.findall(r'(\w+)=([^ ]+)', line))
        rows.append(dict(t=stamp, line=line, bytes=len(data), fields=fields))

required = 'H R P CAL VALID ERR DRIVE FW S1 S2 T2 INA SH1 BV1 ST1 SH2 BV2 ST2 P2 A2 B2 X2 G2 C2 E1 E2 ARM D1 D2 CMDERR'.split()
good = [r for r in rows if all(k in r['fields'] for k in required)]
assert len(good) > 10, 'No complete telemetry stream'
dt = [b['t'] - a['t'] for a, b in zip(good, good[1:])]
rate = (len(good) - 1) / (good[-1]['t'] - good[0]['t'])
summary = dict(port=args.port, baud=115200, lines=len(rows), complete_lines=len(good),
    rate_hz=rate, mean_interval_ms=statistics.mean(dt)*1000,
    min_interval_ms=min(dt)*1000, max_interval_ms=max(dt)*1000,
    max_line_bytes=max(r['bytes'] for r in rows),
    firmware=sorted({r['fields'].get('FW') for r in good}),
    valid_imu_lines=sum(r['fields']['VALID']=='1' and r['fields']['ERR']=='000' for r in good),
    all_disarmed=all(r['fields']['ARM']=='0' and r['fields']['D1']=='+000.0' and r['fields']['D2']=='+000.0' for r in good),
    first=good[0]['line'], last=good[-1]['line'])
out = Path(__file__).resolve().parent / args.output
out.with_suffix('.json').write_text(json.dumps(summary, indent=2)+'\n')
out.with_suffix('.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
print(json.dumps(summary, indent=2))
assert len(good)==len(rows), 'Incomplete/corrupt telemetry lines'
assert summary['firmware']==[args.fw], 'Unexpected firmware marker'
assert summary['valid_imu_lines']==len(good), 'IMU error/freshness failure'
assert summary['all_disarmed'], 'Unexpected actuator state'
if args.fw=='9':
    assert 24 <= rate <= 26, 'Telemetry rate outside 25 Hz tolerance'
    assert max(dt)<0.15, 'Telemetry gap above 150 ms'
print('PASS: live telemetry rate, complete diagnostic fields, IMU validity and disarmed outputs.')
