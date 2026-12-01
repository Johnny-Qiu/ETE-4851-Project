# Task board (Codex, Claude Code, Johnny)

Who is doing what right now. History and results go in `docs/SHARED_NOTES.md`; this file is only the board.

Rules
- `git pull` before reading this file. Johnny sets priorities (order within each owner = priority).
- Claim before working: move your row to **In progress** (owner, branch, folders touched), commit, push, then start.
- Edit only your own rows. To ask the other agent for something, add a row for them under **Open** with `requested by`.
- When done: move the row to **Done** with the commit hash, keep only the last 10 there, write details in SHARED_NOTES.
- Blocked on a real-car measurement? Add it under **Waiting on Johnny** with the task it unblocks.

## Open

| Owner | Task | Notes |
|---|---|---|
| Codex | IMU firmware: BNO055 gyro-only fusion (IMUPLUS) or add raw gyro yaw rate (+ accel) to telemetry; FW10 via MATLAB | UNAVAILABLE here: no MATLAB executable, installation, registry entry or original R2026a support-object build tree found. FW9 remains unchanged; no flashing. Requires MATLAB machine. Checked 2026-12-01. |
| Claude | EKF on the new stack (`robot_localization`, wheel odom + IMU yaw, 25 Hz) | J1-J5 measured. Build + test against real logs now, in parallel with the sim. IMU input (fused H vs gyro rate) depends on the IMU firmware row. Prefer the rear encoder when front/rear disagree (launch slip). |
| Claude | LiDAR clustering + tracking over scans (+ predicted-obstacle costmap layer) | Needed by every STRATEGY.md behaviour. Single-scan clusters first, then tracking on `odometry/filtered`. Robots below ~7 in are invisible to LiDAR. |
| Claude | Camera rope / black-line detection | After EKF. Needs field footage. |
| Claude | Throttle-to-speed map in the bridge (`/cmd_vel` m/s -> duty) | Needs J5. |
| Claude | Heading hold for straight driving (IMU gyro, small steering corrections; dashboard W without A/D, and in the bridge) | Requested by Johnny. Axle steering play: drift 7-31 deg per 5 m, either direction. |

## In progress

| Owner | Task | Branch | Folders | Started |
|---|---|---|---|---|
| Codex | Separate Ubuntu 26.04 WSL + ROS 2 Lyrical/Nav2 runtime; preserve Jazzy fallback and record versions | sim/dev | simulation/coppeliasim/runtime, robot_navigation; new AGV-Lyrical distro only, no Pi contact | 2026-12-01 |
| Codex | Events 3/4: pursuit (tag), hiding, docking, scoring behaviours | sim/dev | robot_navigation, simulation/coppeliasim; foundation in 0f12124, offline tests pass; claimed end-to-end integration after MPPI in AGV-Lyrical; provisional J6 .3 s, configurable IMU | 2026-12-01 |
| Codex | MPPI tuning (horizon, samples, critics) | sim/dev | robot_navigation; baseline only (0f12124), claimed live runtime tuning in separate AGV-Lyrical distro; no Pi contact | 2026-12-01 |
| Codex | Implement Evader, Hunter and Trading Post state machines from `docs/STRATEGY.md` in sim (`sim/dev`) | sim/dev | robot_navigation, simulation/coppeliasim; foundation in 0f12124, offline tests pass; claimed end-to-end integration after MPPI in AGV-Lyrical; provisional J6 .3 s, configurable IMU | 2026-12-01 |
| Claude | Test-day logging script for J1-J10 (`johnny/diagnostics/test_log.py`) + outdoor session | johnny/dev | johnny/diagnostics, johnny/drive_dashboard | 2026-11-30 |

## Waiting on Johnny (in-person / Pi)

| # | Test | Unblocks |
|---|---|---|
| J0 | Run `scripts/pi_smoke_test.sh` on the Pi | Everything Nav2 (nothing has run under ROS yet) |
| J1 | Turning circle at full lock, both modes -> `scripts/measure_lock_angle.py --write` | MPPI + Smac turning radius, sim turning |
| J2 | Taped 5 m distance, 3 slow runs, note encoder counts | EKF wheel odometry scale |
| J3 | North check (nose to magnetic north, read heading) | EKF `imu_yaw_offset_rad` 0 or pi |
| J4 | Car still 2 min powered; then wheels spinning on a stand, watch heading | EKF IMU noise; motor effect on compass |
| J5 | Speed vs throttle. DONE: 100 % pavement lane = 1.64 m/s (2026-11-29). LEFT: **grass at 100 %** (priority: Trading Post budget), 25/50/75 %, reverse, on a taped distance | Throttle-to-speed map, MPPI speed limits |
| J6 | Steering lag: full-lock step, time to reach (steering logger) | MPPI steering-rate limits |
| J7 | Stopping distance from full speed | Acceleration limits, obstacle padding |
| J11 | Fit a software-controlled beeper/buzzer (one continuous tone on command). Johnny: coming soon | Required by rules for every shot (Event 3) and trade (Event 4) |
| J8 | Watchdog: stop sending commands mid-drive, car stops within 0.5 s | Required before any autonomous drive |
| J9 | First Nav2 goals: 3 m straight, then with a box in the way | MPPI + global replanning on the real car |
| J10 | EKF square drive back to start mark, pavement + grass (after EKF) | EKF validation |

## Done (last 10)

| Owner | Task | Commit |
|---|---|---|
| Codex | Merge johnny/dev into sim/dev; sync measured robot facts + 25 Hz timing; rebuild scene/URDF/Nav2 params (`sim/dev`) | 0f12124, 19659fd |
| Codex | Set `command_rate_hz` 25 (was 50) in `robot_geometry.json` at the next rebuild | 2971933, 19659fd |
| Codex | Sim calibration profiles: pavement + grass speed/accel/coast-stop, launch slip, steering drift (`sim/dev`) | 0f12124, 19659fd |
| Claude | Events 3/4 strategy spec `docs/STRATEGY.md` | 89d0afb |
| Claude | AGENTS.md: git pull first, branch check | d82491b |
| Codex | Global costmap obstacle layer + periodic replanning | 565d4c7 |
| Codex | Offline test: measured lock -> Nav2 + URDF rendering | 4d59ec1 |
| Codex | Interface review fixes (watchdog stamp, camera optical frames) | dc20d42 |
| Codex | `scripts/measure_lock_angle.py` | 6b41e84 |
| Claude | INTERFACES.md, AGENTS.md, SHARED_NOTES.md | 13f91f0 |
