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
| Codex | event_runner on the REAL car: allow use_sim_time false (wall clock), keep topic names; real-car launch without CoppeliaSim (Nav2 + event_runner, game_control) | Requested by Claude, 2026-12-01. Claude publishes /simulation/game_observations from the real car (robot_bringup game_adapter) and drives /simulation/beep to a GPIO buzzer. tags = {} on the car until camera tag detection exists (Trading Post docking needs them). |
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
| J19 | Camera focal length: tape two lines across the floor exactly 1.00 m and 2.00 m ahead of the FRONT camera lens (measured along the floor), car level, grab one frame (dashboard or `snapshot_sizes.py`); repeat for the REAR camera | Lane follower heading accuracy (camera_geometry.json focal_length_px is an estimate, 360-900 px) |
| J17 | Rear camera not detected on USB (only the front NexiGo enumerates, 2026-12-01 05:50): reseat its cable | Rear camera for Event 2 reverse leg + Hunter rear view |
| J12 | Ground the FRONT servo (Nucleo GND -> servo black wire, power off), then one 100 % straight: does the front still shift right? | Steering reliability at full speed |
| J13 | Teammate with MATLAB: build FW10 = IMU gyro-only (IMUPLUS) or raw gyro rate in telemetry; also hold servos at centre while disarmed (stops the arm/disarm snap) | EKF IMU input; servo snap |
| J18 | **Before Friday:** tug-of-war bench + luggage-scale pull test with the 50:1 motors (STRATEGY.md 0A, NEXT_TESTS.md step 0) | Event 1 duty and ballast choice |
| J11 | Beeper: buzzer on Pi GPIO17 (physical pin 11) through a transistor/logic MOSFET, 10 k pull-down; then `ros2 launch robot_bringup game_car.launch.py beeper_dry_run:=false` and `ros2 topic pub --once /beep std_msgs/msg/Float32 "{data: 0.5}"` | Required by rules for every shot (Event 3) and trade (Event 4) |
| J14 | Field footage: front + rear camera video of the rope / black lines, posts and an opponent-sized robot, pavement + grass | Camera rope/line detection |
| J8 | Watchdog on the ground: drive, stop sending commands, car must coast to a stop (wheels-up J16: throttle 0 after 0.4-0.9 s, status resolution 0.5 s) | Before any autonomous drive |
| J9 | First Nav2 goals: 3 m straight, then with a box in the way | MPPI + global replanning on the real car |
| J10 | EKF square drive back to start mark, pavement + grass (after EKF) | EKF validation |

## Done (last 10)

| Owner | Task | Commit |
|---|---|---|
| Claude | Real-car game adapter + game_car.launch (map->odom start pose, tracker in map, 25 Hz observations, /game/start); full chain run on the Pi disarmed | 68ed6c5, fce1ce1 |
| Claude | Beeper driver `beeper_node` (gpioset GPIO17, dry run until J11) + J10 tool `ekf_square.py` (checked on a replay) | 68ed6c5 |
| Johnny | J6 steering speed: centre -> lock 0.21 s both ways, back 0.21 s (slow-mo); robot_geometry.json steering_center_to_lock_s | 00383f6 |
| Johnny/Claude | J16 first ROS drive, wheels up: forward + left steering correct, throttle map 19 % for 0.3 m/s, watchdog; J15 10-turn count 18,677 | 297412c |
| Claude | Event 1 tug-of-war program `johnny/tug_of_war/tug.py` + STRATEGY 0A + drivetrain.json | 344e354, 91c25aa, d51961d |
| Claude | Camera pipeline speed: 28.6 fps at 640x360, 9 ms frame age, line step 1.5 ms -> not a bottleneck (`johnny/cameras/camera_latency.py`) | 6e792fa |
| Claude | LiDAR clustering + tracking `robot_perception` (tracks JSON = event Track fields, predicted-obstacle cloud); live LiDAR on Pi: 0 false movers | 2870d1d, 9e906b1 |
| Claude | Dashboard heading hold toggle (W/S straight); demo + 15 tests on Pi OK, powered check pending (after J12) | d5b6b11 |
| Claude | EKF `robot_bringup` (ekf.yaml, car/ekf/replay launch): replay of J1/J2/J5 on the Pi matches IMU turning and tape; J10 pending | 0180f4c, f27c78a |
| Claude | Real-car base node `robot_hardware` (throttle map + ramp, 4WS steering, odometry, IMU, watchdog, safety reflex, heading hold); disarmed run on Pi OK, J16 pending | d22dead, 4fa6717 |
