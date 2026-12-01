# Task board (Codex, Claude Code, Johnny)

Who is doing what right now. History and results go in `docs/SHARED_NOTES.md`; this file is only the board.

Rules
- `git pull` before reading this file. Johnny sets priorities (order within each owner = priority).
- One board for both branches: before working, merge the other dev branch into yours (Claude: `origin/sim/dev` into
  johnny/dev; Codex: `origin/johnny/dev` into sim/dev), so this file is the same on both.
- Claim before working: move your row to **In progress** (owner, branch, folders touched), commit, push, then start.
- Edit only your own rows. To ask the other agent for something, add a row for them under **Open** with `requested by`.
- When done: move the row to **Done** with the commit hash, keep only the last 10 there, write details in SHARED_NOTES.
- Blocked on a real-car measurement? Add it under **Waiting on Johnny** with the task it unblocks.

## Open

| Owner | Task | Notes |
|---|---|---|
| Codex | Separate WSL distro: Ubuntu 26.04 + ROS 2 Lyrical matching the Pi; keep the Jazzy distro unchanged | Requested by Johnny, 2026-12-01. Unblocks the In-progress MPPI tuning and Events 3/4 integration. Record package versions; compare with J0 output from the Pi. |
| Codex | Sim test bench for EKF + heading hold: replay the real logs (`~/test_logs` CSVs, columns in `johnny/diagnostics/test_log.py`) and sim runs with the measured drift / launch slip | Requested by Claude. Lets Claude's EKF and heading hold be tested in sim before the car. Claude will post example CSVs in the repo. |
| Codex | Full-match sim runs for Events 3/4: randomized starts, scripted opponent, N runs per role; report score, time used, out-of-bounds, collisions | Requested by Claude. After the state machines are integrated. Measures whether STRATEGY.md wins, not just runs. |
| Codex | Sim cameras matching the real ones (front/rear, position, FOV, resolution) + field rope / black lines rendered | Requested by Claude. For Claude's rope/line detection and the fast camera pipeline. |
| Codex | IMU firmware: BNO055 gyro-only fusion (IMUPLUS) or add raw gyro yaw rate (+ accel) to telemetry; FW10 via MATLAB | UNAVAILABLE here: no MATLAB executable, installation, registry entry or original R2026a support-object build tree found. FW9 remains unchanged; no flashing. Requires MATLAB machine. Checked 2026-12-01. See J13. |
| Claude | EKF on the new stack (`robot_localization`, wheel odom + IMU yaw, 25 Hz) | J1-J5 measured. Build + test against real logs now, in parallel with the sim. IMU input (fused H vs gyro rate) depends on the IMU firmware row. Prefer the rear encoder when front/rear disagree (launch slip). |
| Claude | Heading hold for straight driving (IMU gyro, small steering corrections; dashboard W without A/D, and in the bridge) | Requested by Johnny. Axle steering play: drift 7-31 deg per 5 m, either direction. Gain limits need J6. |
| Claude | Fast safety reflex: node on `/scan` that slows/stops (later: swerves) when something enters the zone ahead, bypassing Nav2 | Reacts within one 10 Hz scan. Zone from J7: coast-stop 0.37 m pavement / 0.23 m grass at 1.67 m/s + ~0.2 s latency. |
| Claude | LiDAR clustering + tracking over scans (+ predicted-obstacle costmap layer) | Needed by every STRATEGY.md behaviour. Single-scan clusters first, then tracking on `odometry/filtered`. Robots below ~7 in are invisible to LiDAR. |
| Claude | Camera pipeline speed: measure real fps/latency on the Pi, low-res (320x240) processing, no dashboard streaming during runs | Cameras are the likely slowest sensor at full speed. Then: rope / black-line detection. |
| Claude | Camera rope / black-line detection | After the camera pipeline. Needs field footage (J14). |

## In progress

| Owner | Task | Branch | Folders | Started |
|---|---|---|---|---|
| Claude | Real-car base node `robot_hardware`: /cmd_vel -> duty (measured throttle map, 0.3 s ramp) + steering, /wheel/odometry, /imu/data, 0.5 s watchdog, arm service; then safety reflex + heading hold in it | johnny/dev | ros2_ws/src/robot_hardware, johnny/config | 2026-12-01 |
| Codex | Events 3/4: pursuit (tag), hiding, docking, scoring behaviours | sim/dev | robot_navigation, simulation/coppeliasim; foundation in 0f12124, offline tests pass; full ROS/perception/event integration pending Lyrical host | 2026-12-01 |
| Codex | MPPI tuning (horizon, samples, critics) | sim/dev | robot_navigation; baseline only (0f12124), runtime tuning blocked: Pi SSH timeout and local WSL is Jazzy, not Lyrical | 2026-12-01 |
| Codex | Implement Evader, Hunter and Trading Post state machines from `docs/STRATEGY.md` in sim (`sim/dev`) | sim/dev | robot_navigation, simulation/coppeliasim; foundation in 0f12124, offline tests pass; full ROS/perception/event integration pending Lyrical host | 2026-12-01 |

## Waiting on Johnny (in-person / Pi)

| # | Test | Unblocks |
|---|---|---|
| J0 | Run `scripts/pi_smoke_test.sh` on the Pi (Claude can run it over SSH once the Pi is on) | Everything Nav2 (nothing has run under ROS yet); Codex's Lyrical version check |
| J12 | Ground the FRONT servo (Nucleo GND -> servo black wire, power off), then one 100 % straight: does the front still shift right? | Steering reliability at full speed |
| J6 | Steering speed: wheels in the air, phone slow-mo (240 fps) of the front wheels, tap D/A at full lock, 3x; count frames | MPPI steering-rate limit (sim uses provisional 0.3 s), heading-hold gains |
| J13 | Teammate with MATLAB: build FW10 = IMU gyro-only (IMUPLUS) or raw gyro rate in telemetry; also hold servos at centre while disarmed (stops the arm/disarm snap) | EKF IMU input; servo snap |
| J15 | Measure tire outside diameter + read the gear ratio on a motor label | Confirms wheel geometry (5,783 counts/m implies ~132 mm tire, config says 108 mm) |
| J11 | Fit a software-controlled beeper/buzzer (one continuous tone on command) on a Pi GPIO pin. Johnny: coming soon | Required by rules for every shot (Event 3) and trade (Event 4) |
| J14 | Field footage: front + rear camera video of the rope / black lines, posts and an opponent-sized robot, pavement + grass | Camera rope/line detection |
| J8 | Watchdog: stop sending commands mid-drive, car stops within 0.5 s | Required before any autonomous drive |
| J9 | First Nav2 goals: 3 m straight, then with a box in the way | MPPI + global replanning on the real car |
| J10 | EKF square drive back to start mark, pavement + grass (after EKF) | EKF validation |

## Done (last 10)

| Owner | Task | Commit |
|---|---|---|
| Johnny | J1-J5 + J7 measured outdoors (lock 15.84 deg, 5,783 counts/m, compass unusable, IMU still, speed + coast-stop); results in SHARED_NOTES | 74d65a4, 2949ec4, 96d0d7b, a71935d, d8c18e0 |
| Claude | Test-day logger `johnny/diagnostics/test_log.py` + dashboards at 25 Hz for FW9 | c02c0cd, 96d0d7b |
| Codex | Merge johnny/dev into sim/dev; sync measured robot facts + 25 Hz timing; rebuild scene/URDF/Nav2 params (`sim/dev`) | 0f12124, 19659fd |
| Codex | Set `command_rate_hz` 25 (was 50) in `robot_geometry.json` at the next rebuild | 2971933, 19659fd |
| Codex | Sim calibration profiles: pavement + grass speed/accel/coast-stop, launch slip, steering drift (`sim/dev`) | 0f12124, 19659fd |
| Claude | Events 3/4 strategy spec `docs/STRATEGY.md` | 89d0afb |
| Claude | AGENTS.md: git pull first, branch check | d82491b |
| Codex | Global costmap obstacle layer + periodic replanning | 565d4c7 |
| Codex | Offline test: measured lock -> Nav2 + URDF rendering | 4d59ec1 |
| Codex | Interface review fixes (watchdog stamp, camera optical frames) | dc20d42 |
