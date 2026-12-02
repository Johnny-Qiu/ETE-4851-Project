# Separate Lyrical runtime (sim/dev)

AGV-Lyrical is Ubuntu 26.04.1 WSL2, ROS Lyrical, Nav2 1.5.2, Python 3.14.4.
Source `/opt/agv-lyrical/environment.bash` and `/opt/agv-lyrical/install/setup.bash`.
`build.sh` builds the Codex packages and runs version/plugin/schema and inactive
bringup checks. AGV-Nav2 is the protected Jazzy fallback; leave it untouched.
No script contacts the Pi or controls hardware.

## Current validation — 2026-12-01

All 28 native-paced controller trials PASS: two repeats of straight, signed
reverse, offset turn, unknown-box obstacle, post staging, circle and coast on
each surface. Zero collision steps; resting goal error <0.12 m/rad, final
speed <0.02 m/s. Full metrics, limits and selected values are in
`reports/MPPI_TUNING.md` and `reports/mppi_stopped_matrix.json` (paths relative
to simulation/coppeliasim). Nav2 launch defaults to config/mppi_tuned.json.
This is truth-localized simulation tuning, not real-car/EKF or full-game validation.

The built-in Ackermann model uses the opposite-phase equivalent radius
0.3965098 m, no crab. Speed caps are source-derived (grass 1.51 / pavement 1.67 m/s).
Measured J6 0.21 s is read from robot_geometry.json and physically enforced;
MPPI az_max does not exactly model steering rate. Callbacks are 20 ms with
unchanged 5 ms Newton dynamics; feedback/IMU 25 Hz, LiDAR 10 Hz, cameras 30 Hz.

## Running

Windows CoppeliaSim uses dedicated port 23010. From AGV-Lyrical use the desktop
LAN address (`--sim-host 192.168.86.53` here); the WSL gateway timed out. No
firewall changes are needed by these scripts.

Run native_pacer.py beside CoppeliaSim with native Python and requirements.txt:

```powershell
python simulation/coppeliasim/runtime/native_pacer.py --port 23010
```

The helper waits for a fresh fingerprint-matching explicit run request, opens
no new listener and never restarts an expired/handled request. Stop it when idle.
The simulator must be stopped before acceptance.py, benchmark.py or event_match.py.
Do not run scene-changing tools concurrently.

WSL acceptance.py accepts --surface, --case, --output, --native-pacer and
--tuning-file. The harness deliberately uses the original untuned baseline
when --tuning-file is empty; user-facing Nav2 launch defaults to the selected
profile. benchmark.py runs sequential candidates/cases/repeats and checkpoints
every result; use a fresh output/runs directory when changing source/profile.
Resume skips existing trial keys, including failures.

Sensor samples are queued; bounded overflow fails. /clock is published in the
I/O worker, independently of image conversion. JPEG transport (requested quality
90) decodes to upright 640x360 bgr8. Acceptance requires stamped rates, near-real
time and wall-arrival p95 bounds: wheel/IMU 80 ms, LiDAR 150 ms, cameras 70 ms,
commands 80 ms. Native collision telemetry latches every callback. Coast is
measured from actual actuator release, with command-to-stop delay separate.

## Limits and history

IMU gyro_only mode is an ideal raw-frame proxy, not calibrated sensor noise;
relative and disabled modes are explicit alternatives. Truth localization must
never run beside the real EKF/localization. Full event matches, real perception,
random starts/opponents, camera calibration and hardware transfer remain pending.

Earlier timing and tuning failures remain in live_timing_history.json and
mppi_* reports. In particular magnitude-only reverse tests missed a signed-force
API bug, now fixed and covered by signed physical/encoder checks; old reverse
results are superseded. Discrete-/clock inf-Hz deadline warnings are not direct
MPPI CPU measurements; command arrival gaps are reported separately.
