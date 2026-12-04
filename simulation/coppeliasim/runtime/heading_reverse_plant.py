"""Compare reverse gains using a J6 steering plant and a separate weave stress model."""

import argparse
from collections import deque
import csv
from dataclasses import asdict, dataclass
import hashlib
import itertools
import json
import math
from pathlib import Path
import statistics
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_hardware'))
from robot_hardware.drive_model import DriveModel
from robot_hardware.heading_hold import HeadingHold

BRIDGE_LATENCY_S = .06
STEP_S = .005


@dataclass(frozen=True)
class Response:
    """Effective reverse response. Only the separate J6/latency inputs are measured."""
    feedback_lag_s: float = 0.
    yaw_gain: float = 1.
    soft_steer_knee_rad: float = 0.


def dominant_period(times, values):
    """Estimate the dominant 2–5 s harmonic on the recorded sample timestamps."""
    mean = statistics.mean(values)
    centered = [value - mean for value in values]
    origin = times[0]
    times = [value - origin for value in times]
    best = (-1., 0.)
    for index in range(151):
        frequency = .20 + index * .002
        omega = 2 * math.pi * frequency
        real = sum(value * math.cos(omega * t) for t, value in zip(times, centered))
        imag = sum(value * math.sin(omega * t) for t, value in zip(times, centered))
        best = max(best, (real * real + imag * imag, frequency))
    return 1 / best[1]


def run(geometry, model, response, speed, drift, legacy):
    hold = HeadingHold(reverse_kp=2.5, reverse_ki=1.5, reverse_integral_limit=.4) if legacy else HeadingHold()
    hold.target = 0.  # Heading before a two-degree disturbance at the turnaround.
    yaw = math.radians(2.)
    feedback_steps = round(response.feedback_lag_s / STEP_S)
    history = deque([yaw] * (feedback_steps + 1), maxlen=feedback_steps + 1)
    pending = deque()
    command_period = 1 / geometry['command_rate_hz']
    command_steps = round(command_period / STEP_S)
    delay_steps = round(BRIDGE_LATENCY_S / STEP_S)
    steer_step = model.lock * STEP_S / geometry['steering_center_to_lock_s']
    steer = requested = lateral = 0.
    rows = []
    for step in range(round(20 / STEP_S)):
        now = step * STEP_S
        if step % command_steps == 0:
            delta = hold.correction(speed, 0., history[0], command_period, model)
            pending.append((step + delay_steps, delta))
            rows.append(dict(time_s=now, steering=model.steering_for(delta),
                             heading_deg=math.degrees(yaw), lateral_m=lateral))
        if pending and pending[0][0] == step:
            _, requested = pending.popleft()
        steer += max(-steer_step, min(steer_step, requested - steer))
        knee = response.soft_steer_knee_rad
        effective = knee * math.tanh(steer / knee) if knee else steer
        yaw_rate = response.yaw_gain * model.yaw_rate(speed, effective) + speed * math.radians(drift) / 5
        yaw += yaw_rate * STEP_S
        lateral += speed * math.sin(yaw) * STEP_S
        history.append(yaw)
    return rows


def metrics(rows, start=8.):
    tail = [row for row in rows if row['time_s'] >= start]
    steering = [row['steering'] for row in tail]
    span = max(steering) - min(steering)
    period = None
    if span > .02:
        period = dominant_period([row['time_s'] for row in tail], steering)
    return dict(steering_peak_to_peak=span, dominant_period_s=period,
                peak_yaw_error_deg=max(abs(row['heading_deg']) for row in tail),
                lateral_m_at_20_s=rows[-1]['lateral_m'])


def field_reference(path):
    with path.open(encoding='utf-8', newline='') as file:
        all_rows = list(csv.DictReader(file))
    reverse = [row for row in all_rows if row['phase'] == 'DOWN']
    forward = [float(row['steering']) for row in all_rows if row['phase'] == 'UP']
    speed = statistics.median(float(row['v']) for row in reverse)
    steering = [float(row['steering']) for row in reverse]
    period = dominant_period([float(row['t']) for row in reverse[25:]], steering[25:])
    return dict(file=path.name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                reverse_rows=len(reverse), reverse_median_speed_mps=speed,
                steering_min=min(steering), steering_max=max(steering),
                forward_steering_min=min(forward), forward_steering_max=max(forward),
                dominant_period_s=period, heading_rows=sum(bool(row['heading']) for row in reverse))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--field-log', type=Path, help='Optional original blind-race CSV')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    geometry = json.loads((ROOT / 'johnny/config/robot_geometry.json').read_text())
    setup = json.loads((ROOT / 'johnny/config/drive_setup.json').read_text())
    model = DriveModel(geometry, setup)
    top_speed = model.top_speed
    drift_min, drift_max = geometry['drive_calibration']['steering_drift_deg_per_5m_range']
    timing_only = Response()
    # Fit a delayed, soft small-angle response to observed period and swing.
    # Missing field yaw/axle response makes those effects non-identifiable.
    stress = Response(.61, .80, .028)
    cases = {}
    traces = {}
    for name, response in (('timing_only', timing_only), ('fitted_stress', stress)):
        for legacy in (True, False):
            label = f'{name}_{"legacy" if legacy else "tuned"}'
            rows = run(geometry, model, response, -top_speed, drift_min, legacy)
            cases[label] = metrics(rows)
            traces[label] = rows[::5]
    field_speed = field_reference(args.field_log) if args.field_log else None
    if field_speed:
        for legacy in (True, False):
            label = f'fitted_field_speed_{"legacy" if legacy else "tuned"}'
            rows = run(geometry, model, stress, field_speed['reverse_median_speed_mps'], drift_min, legacy)
            cases[label] = metrics(rows)
            traces[label] = rows[::5]
    variants = []
    for lag, gain, knee, sign, drift in itertools.product(
            (.50, .61, .70), (.75, .80, 1.), (.023, .028, .033), (-1, 1), (drift_min, drift_max)):
        response = Response(lag, gain, knee)
        rows = run(geometry, model, response, -top_speed, sign * drift, False)
        variants.append(dict(response=asdict(response), drift_deg_per_5m=sign * drift,
                             **metrics(rows, start=12.)))
    legacy = cases['fitted_stress_legacy']
    tuned = cases['fitted_stress_tuned']
    checks = dict(
        timing_only_does_not_reproduce=cases['timing_only_legacy']['steering_peak_to_peak'] < .02,
        baseline_period=3.0 <= legacy['dominant_period_s'] <= 4.0,
        baseline_swing=.12 <= legacy['steering_peak_to_peak'] <= .20,
        tuned_no_sustained_weave=tuned['steering_peak_to_peak'] < .01,
        stress_variants_below_threshold=all(row['steering_peak_to_peak'] < .02 for row in variants))
    result = dict(
        scope='Constant-speed 4WS comparison. Fitted stress response is an unmeasured proxy, not a diagnosis.',
        speed_mps=-top_speed, command_rate_hz=geometry['command_rate_hz'],
        steering_center_to_lock_s=geometry['steering_center_to_lock_s'], latency_s=BRIDGE_LATENCY_S,
        heading_hold_sha256=hashlib.sha256(
            (ROOT / 'ros2_ws/src/robot_hardware/robot_hardware/heading_hold.py').read_text(
                encoding='utf-8').encode('utf-8')).hexdigest(),
        fitted_response=asdict(stress), disturbance_deg=2., field=field_speed,
        legacy_reverse_gains=[2.5, 1.5, .4],
        tuned_reverse_gains=[HeadingHold().reverse_kp, HeadingHold().reverse_ki, HeadingHold().reverse_integral_limit],
        cases=cases, traces=traces, stress_variants=variants, checks=checks)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(dict(cases=cases, field=field_speed, checks=checks,
                          worst_tuned_steering_span=max(row['steering_peak_to_peak'] for row in variants)),
                     indent=2))
    return 0 if all(checks.values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
