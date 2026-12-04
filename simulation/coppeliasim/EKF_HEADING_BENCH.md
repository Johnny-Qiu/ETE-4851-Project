# EKF / heading-hold bench — 2026-12-01

The bench is complete; **EKF replay 13/13 PASS**. Native heading hold execution
is valid in all8 cases, while four hold cases **FAIL** the explicitly chosen
quality targets of <0.12 m lateral and <2 degrees stopped heading error. These
targets are QA choices, not measured robot facts or competition rules. No
hardware/localization-owned source or parameter was edited. No Pi connected.

## Actual components under test

- Read-only robot_bringup.Replay.publish provides exactly the real FW9 encoder,
  servo-pulse and IMU conversion. CSV and gzip inputs are supported by our
  harness; source row stamps/inter-row intervals are preserved at10x /clock.
- Installed robot_localization ekf_node uses the unchanged real config/ekf.yaml:
  25 Hz, two-dimensional, wheel vx/vy/yaw-rate, differential IMU orientation,
  absolute compass not fused, IMU yaw variance0.001. Identity imu_link TF matches
  the remapped FW9 real-car adapter, not the simulator's raw upside-down IMU.
- Native CoppeliaSim runs the actual HeadingHold/DriveModel classes, paired with
  the calibrated plant, source J6=0.21s, +/-31deg/5m drift, forward/reverse,
  full-speed step, 5m powered path then coast. This intentionally stresses
  0.15s/0.07m front launch slip; it excludes base_node's optional0.3s throttle
  ramp. Command/feedback25Hz, physics20ms with5ms Newton substeps.
- Native telemetry is exported as the Replay-required subset of FW9 columns,
  with already-negative-forward encoder counts, actual virtual steering/pulses
  and ideal relative heading plus the first j4c heading as a constant offset.
  Native pose truth is recorded independently. No calibrated IMU/magnetic noise.

## Results

reports/ekf_replay.json captures all13 checks, source/input hashes, exact
windows, parameter readbacks, final covariance, turns, and shadow hold/slip
counts. All output is finite with nonnegative covariance and complete coverage.

| Real recording | EKF endpoint distance m | Tape m | EKF turn degrees | IMU turn degrees |
|---|---:|---:|---:|---:|
| J2 run1,1705–1725s | 4.6048 | 4.616 | 7.26 | 7.50 |
| J2 run2,1854–1873s | 4.3809 | 4.394 | 9.32 | 9.50 |
| J2 run3,1941–1962s | 4.8682 | 4.877 | 7.12 | 6.90 |
| J1 circles,454–490s | no pose truth | — | 933.91 | 934.00 |
| j4c whole0–540s | 0.0001 | stationary | -263.50 | -272.00 |

J2 lateral estimates0.619/0.704/0.863m have no corresponding tape cross-track
truth, so no lateral accuracy claim follows. The radius of the final position
is compared to the stated tape distances with10% gates. j4c undercounts IMU
turn by8.5degrees/3.1%, passing the5% consistency gate, not perfect tracking.
Its three hand turns total near270degrees; this is approximate manual evidence.
IMU consistency alone is not external heading accuracy. J10 square remains
needed for real pose validation. HeadingHold shadow outputs on historical rows
are counterfactual; they cannot show closed-loop improvement on that real drive.

For the eight synthetic native cases (hold on/off x forward/reverse x both
drift signs), actual EKF final error0.00027–0.02595m, yaw closely follows native
truth; gates are0.15m/3degrees. WheelOdometry's existing slower-axle rejection
detects five launch-slip samples, removing0.0350m mean-encoder bias and matching
rear encoder travel in either direction. This does not prove rejection of
common slip on both axles.

reports/heading_bench.json preserves the physical heading result separately:
baseline lateral1.569–1.578m and stopped yaw33.96–34.58degrees; hold lateral
~0.1814–0.1816m and stopped yaw~2.41–2.44degrees after~5.43m. Powered-release
yaw~0.66degrees; zero-request reset/centred steering lets coast add yaw.
Peak correction~0.81degrees. All cases finite/stopped/no contacts. The controller
has no lateral sensor, so it cannot directly correct accumulated cross-track
error. Claude follow-up requested; no quality gate was relaxed or controller
tuned here. Initial diagnostic report retains the corrected encoder-export
sign error and is excluded from EKF inputs.

## Reproduce

Native Windows Python with the dedicated stopped simulator on23010 (pacer idle):

```powershell
& 'C:/Users/johnn/.codex/tools/agv-python/python.exe' simulation/coppeliasim/runtime/heading_bench.py --output C:/Users/johnn/.codex/tools/agv-heading-bench_NEW
```

Exit1 currently means the retained quality-target failures, after exporting
all8 telemetry.csv/truth.json files and restoring the saved Events scene.
Use a fresh output folder for new source. Then in AGV-Lyrical:

```bash
source /opt/agv-lyrical/environment.bash
source /opt/agv-lyrical/install/setup.bash
export ROS_DOMAIN_ID=118
cd /mnt/c/Users/johnn/Projects/ETE-4851-Project
python3 simulation/coppeliasim/runtime/ekf_replay_bench.py \
  --output /opt/agv-lyrical/runs/ekf_replay_NEW \
  --native-inputs /mnt/c/Users/johnn/.codex/tools/agv-heading-bench_NEW
```

The real hardware/bringup packages are built read-only into /opt/agv-lyrical,
not the source tree. New timestamps require no real-time hardware. The replay
publishes only wheel odometry, IMU and /clock in isolated localhost domain118;
it launches only the EKF, never base_node, serial, arming or /cmd_vel. Cached
case results are reused, so choose a new output after numerical source changes.
Current local full traces: /opt/agv-lyrical/runs/ekf_replay_v1 and native inputs
C:/Users/johnn/.codex/tools/agv-heading-bench-v2. All checks are reproducible from
checked-in sources/logs plus freshly generated native input.
## 2026-12-03 reverse weave comparison

The 100% blind-race return log `blind_20261202_180010.csv` has 430 DOWN
samples. Median wheel speed was −1.764 m/s. Steering ranged from −0.097 to
+0.061 (normalized commands), with a dominant period of 3.68 s after the
first second. Forward commands ranged from −0.046 to +0.042. The log's
heading column is empty.

The separate `runtime/heading_reverse_plant.py` test runs the actual
HeadingHold and DriveModel in 4WS at 25 Hz with a 5 ms plant step, J6
centre-to-lock time 0.21 s and 0.06 s command latency. The timing-only
plant settles with either set of gains. A fitted stress response adds
0.61 s effective heading feedback lag, 0.80 yaw gain and a soft steering
response with a 0.028 rad knee. These are proxy parameters fitted to the
observed weave range, with no injected periodic disturbance. The log
cannot identify the actual yaw/servo response or the cause of the weave.

| Fitted stress case | Steering peak-to-peak | Dominant period | Peak heading error after 8 s |
|---|---:|---:|---:|
| Legacy at −1.67 m/s | 0.16179 | 3.50 s | 7.27° |
| Tuned at −1.67 m/s | 0.00100 | Below 0.02 period-report threshold | 0.13° |
| Legacy at −1.764 m/s | 0.16152 | 3.50 s | 7.67° |
| Tuned at −1.764 m/s | 0.00098 | Below 0.02 period-report threshold | 0.13° |

The 108 tuned stress variants cover both signs of the measured drift
range, lag from 0.50 to 0.70 s and varied gain/knee. All remained below
0.02 peak-to-peak after 12 s. The most adverse case still drifted 1.30 m
laterally by 20 s. These checks establish modeled weave suppression.
Lane containment and tuning on the real ramp need separate verification.

```powershell
python simulation/coppeliasim/runtime/heading_reverse_plant.py --output "$env:TEMP/heading_reverse_NEW.json"
```

Pass `--field-log` with the original Pi CSV to include field statistics and
both fitted comparisons at the logged reverse speed. The checked-in report
`reports/heading_reverse_20261203.json` includes them.
