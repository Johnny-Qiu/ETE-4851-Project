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
| Claude | Camera rope / black-line detection | After the camera pipeline. Needs field footage (J14). |

## In progress

| Owner | Task | Branch | Folders | Started |
|---|---|---|---|---|
| Codex | Separate WSL distro: Ubuntu 26.04 + ROS 2 Lyrical matching the Pi; keep the Jazzy distro unchanged | sim/dev | simulation/coppeliasim/runtime; AGV-Lyrical Ubuntu 26.04.1 created; resuming after user enabled virtualization; convert only AGV-Lyrical to WSL2 and complete installation; Jazzy unchanged; 3f979dd | 2026-12-01 |
| Codex | Events 3/4: pursuit (tag), hiding, docking, scoring behaviours | sim/dev | robot_navigation, simulation/coppeliasim; offline foundation ready, live integration waits for WSL2 + MPPI; J6 provisional .3 s, configurable IMU (3f979dd) | 2026-12-01 |
| Codex | MPPI tuning (horizon, samples, critics) | sim/dev | robot_navigation; prepared live bench/tuning candidates in 3f979dd; resume live tuning after WSL2 installation; no Pi contact | 2026-12-01 |
| Codex | Implement Evader, Hunter and Trading Post state machines from `docs/STRATEGY.md` in sim (`sim/dev`) | sim/dev | robot_navigation, simulation/coppeliasim; offline foundation ready, live integration waits for WSL2 + MPPI; J6 provisional .3 s, configurable IMU (3f979dd) | 2026-12-01 |

## Waiting on Johnny (in-person / Pi)

| # | Test | Unblocks |
|---|---|---|
| J16 | First ROS drive, wheels in the air: follow `docs/NEXT_TESTS.md` step 3 (`johnny/diagnostics/ros_drive_check.py` guides it, includes the J8 watchdog check) | Base node sign checks; then J9 / J10 |
| J17 | Rear camera not detected on USB (only the front NexiGo enumerates, 2026-12-01 05:50): reseat its cable | Rear camera for Event 2 reverse leg + Hunter rear view |
| J12 | Ground the FRONT servo (Nucleo GND -> servo black wire, power off), then one 100 % straight: does the front still shift right? | Steering reliability at full speed |
| J6 | Steering speed: wheels in the air, phone slow-mo (240 fps) of the front wheels, tap D/A at full lock, 3x; count frames | MPPI steering-rate limit (sim uses provisional 0.3 s), heading-hold gains |
| J13 | Teammate with MATLAB: build FW10 = IMU gyro-only (IMUPLUS) or raw gyro rate in telemetry; also hold servos at centre while disarmed (stops the arm/disarm snap) | EKF IMU input; servo snap |
| J18 | **Before Friday:** tug-of-war bench + luggage-scale pull test with the 50:1 motors (STRATEGY.md 0A, NEXT_TESTS.md step 0) | Event 1 duty and ballast choice |
| J15 | Wheels in the air: turn one tire exactly 10 turns by hand, note the E1 count change (tire OD and gear ratio are known, see drivetrain.json) | Explains parts 7,074 vs measured 5,783 counts/m |
| J11 | Fit a software-controlled beeper/buzzer (one continuous tone on command) on a Pi GPIO pin. Johnny: coming soon | Required by rules for every shot (Event 3) and trade (Event 4) |
| J14 | Field footage: front + rear camera video of the rope / black lines, posts and an opponent-sized robot, pavement + grass | Camera rope/line detection |
| J8 | Watchdog: stop sending commands mid-drive, car stops within 0.5 s | Required before any autonomous drive |
| J9 | First Nav2 goals: 3 m straight, then with a box in the way | MPPI + global replanning on the real car |
| J10 | EKF square drive back to start mark, pavement + grass (after EKF) | EKF validation |

## Done (last 10)

| Owner | Task | Commit |
|---|---|---|
| Claude | Event 1 tug-of-war program `johnny/tug_of_war/tug.py` + STRATEGY 0A + drivetrain.json | 344e354, 91c25aa, d51961d |
| Claude | Camera pipeline speed: 28.6 fps at 640x360, 9 ms frame age, line step 1.5 ms -> not a bottleneck (`johnny/cameras/camera_latency.py`) | 6e792fa |
| Claude | LiDAR clustering + tracking `robot_perception` (tracks JSON = event Track fields, predicted-obstacle cloud); live LiDAR on Pi: 0 false movers | 2870d1d, 9e906b1 |
| Claude | Dashboard heading hold toggle (W/S straight); demo + 15 tests on Pi OK, powered check pending (after J12) | d5b6b11 |
| Claude | EKF `robot_bringup` (ekf.yaml, car/ekf/replay launch): replay of J1/J2/J5 on the Pi matches IMU turning and tape; J10 pending | 0180f4c, f27c78a |
| Claude | Real-car base node `robot_hardware` (throttle map + ramp, 4WS steering, odometry, IMU, watchdog, safety reflex, heading hold); disarmed run on Pi OK, J16 pending | d22dead, 4fa6717 |
| Johnny/Claude | J0 Pi smoke test PASS (Lyrical, Nav2 1.5.2, build, 20 s headless bringup) | 4fa6717 |
| Johnny | J1-J5 + J7 measured outdoors (lock 15.84 deg, 5,783 counts/m, compass unusable, IMU still, speed + coast-stop); results in SHARED_NOTES | 74d65a4, 2949ec4, 96d0d7b, a71935d, d8c18e0 |
| Claude | Test-day logger `johnny/diagnostics/test_log.py` + dashboards at 25 Hz for FW9 | c02c0cd, 96d0d7b |
| Codex | Merge johnny/dev into sim/dev; sync measured robot facts + 25 Hz timing; rebuild scene/URDF/Nav2 params (`sim/dev`) | 0f12124, 19659fd |
