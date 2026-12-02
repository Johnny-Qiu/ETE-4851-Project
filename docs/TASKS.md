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
| Codex | Event 2 `race_runner` (robot_navigation): STRATEGY 0B LAUNCH/UPHILL/TURN/RETURN/FINISH from `/race/lane`, `/cmd_vel` + `/drive/steer_mode`; brake point from J7 stopping data; lane lost > 0.2 s -> throttle 0; real-car launch with use_sim_time false; offline tests + sim run report (time, max lane deviation, tape overshoot) | Requested by Johnny, 2026-12-01. Claude provides the real `/race/lane` detector and steer_mode in base_node. Use robot_navigation/race_braking.py with the shared camera mounts (see simulation/coppeliasim/CAMERAS.md). |
| Codex | event_runner on the REAL car: allow use_sim_time false (wall clock), keep topic names; real-car launch without CoppeliaSim (Nav2 + event_runner, game_control) | Requested by Claude, 2026-12-01. Claude publishes /simulation/game_observations from the real car (robot_bringup game_adapter) and drives /simulation/beep to a GPIO buzzer. tags = {} on the car until camera tag detection exists (Trading Post docking needs them). |
| Codex | Sim test bench for EKF + heading hold: replay the real logs (`~/test_logs` CSVs, columns in `johnny/diagnostics/test_log.py`) and sim runs with the measured drift / launch slip | Requested by Claude. Lets Claude's EKF and heading hold be tested in sim before the car. Claude will post example CSVs in the repo. |
| Codex | Full-match sim runs for Events 3/4: randomized starts, scripted opponent, N runs per role; report score, time used, out-of-bounds, collisions | Requested by Claude. After the state machines are integrated. Measures whether STRATEGY.md wins, not just runs. |
| Codex | Sim cameras matching the real ones (front/rear, position, FOV, resolution) + field rope / black lines rendered | Requested by Claude. For Claude's rope/line detection and the fast camera pipeline. |
| Codex | IMU firmware: BNO055 gyro-only fusion (IMUPLUS) or add raw gyro yaw rate (+ accel) to telemetry; FW10 via MATLAB | UNAVAILABLE here: no MATLAB executable, installation, registry entry or original R2026a support-object build tree found. FW9 remains unchanged; no flashing. Requires MATLAB machine. Checked 2026-12-01. See J13. |
| Claude | Include optional referee_start_s in game_adapter observations, using the same ROS-clock start stamp as relative track seen values | Requested by Codex, 2026-12-01. Event adapter accepts this field; prevents freshly received tracks appearing a frame in the future because start was latched on receipt. Existing senders remain compatible. See robot_navigation/EVENTS.md. |
| Claude | Investigate native race-frame false tape from a transverse concrete-tile joint | Requested by Codex, 2026-12-01. reports/race_front.png: LaneDetector reports 0.95 m, true turn tape 3.83 m; rear error ~0.09 m. See simulation/coppeliasim/reports/race_camera_detector.json and RACE.md. Thin joints retained as a realistic ambiguity; no perception edits by Codex. |
| Claude | Check lane.py ground_to_pixel pitch sign against ground_points; add exact inverse round-trip regression | Requested by Codex, 2026-12-01: native 1/2 m camera markers expose opposite pitch signs in the synthetic projection helper; see newest SHARED_NOTES. Detector ground_points left unchanged. |
| Claude | Fallback: take over Events 3/4 (Evader, Hunter, Trading Post state machines; pursuit, hiding, docking, scoring) on sim/dev if Codex hits its weekly usage limit | Requested by Johnny, 2026-12-01. Not started; Codex keeps these rows until it stops. Codex: before nearing the limit, commit and push everything (no untracked work) and append a "Codex handoff" note to SHARED_NOTES.md: done / half-done / next step, exact commands to build and run the sim tests, known failures, chosen MPPI candidate. Claude then claims the Events 3/4 rows and continues from that note. |

## In progress

| Owner | Task | Branch | Folders | Started |
|---|---|---|---|---|
| Claude | Event 2 lane + tape detector: code + offline tests done (b374a1e); pending Pi build/rate check, J19 focal, J20 real-lane tuning | johnny/dev | robot_perception, johnny/cameras | 2026-12-01 |
| Codex | Events 3/4: pursuit (tag), hiding, docking, scoring behaviours | sim/dev | robot_navigation, simulation/coppeliasim; offline foundation ready; Lyrical build/audit pass (a7137ea); J6 measured .21 s; live timing PASS (548efd8); MPPI selected bc6806c (28/28); event referee/native opponent ready; live Evader PASS 106.9 s and Hunter valid-shot PASS 72.8 s, zero contacts; Trader 4 valid trades + exit 236 s, zero contacts; fails reverse bound, clarification pending | 2026-12-01 |
| Codex | Implement Evader, Hunter and Trading Post state machines from `docs/STRATEGY.md` in sim (`sim/dev`) | sim/dev | robot_navigation, simulation/coppeliasim; offline foundation ready; Lyrical build/audit pass (a7137ea); J6 measured .21 s; live timing PASS (548efd8); MPPI selected bc6806c (28/28); event referee/native opponent ready; live Evader PASS 106.9 s and Hunter valid-shot PASS 72.8 s, zero contacts; Trader 4 valid trades + exit 236 s, zero contacts; fails reverse bound, clarification pending | 2026-12-01 |

| Codex | Event 2 race course in sim: 1.524 m lanes (60 in tiles), uphill grade (parameter), black turnaround + start tape, front/rear sim cameras as mounted; publish `/race/lane` from ground truth; honour `/drive/steer_mode` in the plant | sim/dev | simulation/coppeliasim, robot_navigation, robot_description; explicit grade/length parameters; preparing while Trader reverse-bound clarification is pending | 2026-12-01 |

## Waiting on Johnny (in-person / Pi)

| # | Test | Unblocks |
|---|---|---|
| J20 | Lane footage: on the race tiles (or two black tape lines 1.524 m apart on a floor), `ros2 launch robot_perception lane.launch.py debug:=true`, push the car slowly centred, then 0.3 m off-centre, then angled ~10 deg; save a few front + rear frames | Lane detector tuning (dark threshold, false-lane rejection) |
| J19 | Camera focal length: tape two lines across the floor exactly 1.00 m and 2.00 m ahead of the FRONT camera lens (measured along the floor), car level, grab one frame (dashboard or `snapshot_sizes.py`); repeat for the REAR camera | Lane follower heading accuracy (camera_geometry.json focal_length_px is an estimate, 360-900 px) |
| J12 | Ground the FRONT servo (Nucleo GND -> servo black wire, power off), then one 100 % straight: does the front still shift right? | Steering reliability at full speed |
| J13 | Only if the snap remains after J12: teammate with MATLAB builds FW10 holding servos at centre while disarmed. IMU part dropped (j4c turn-hold test: no compass pull) | Servo snap |
| J18 | **Before Friday:** tug-of-war bench + luggage-scale pull test with the 50:1 motors (STRATEGY.md 0A, NEXT_TESTS.md step 0) | Event 1 duty and ballast choice |
| J11 | Beeper: buzzer on Pi GPIO17 (physical pin 11) through a transistor/logic MOSFET, 10 k pull-down; then `ros2 launch robot_bringup game_car.launch.py beeper_dry_run:=false` and `ros2 topic pub --once /beep std_msgs/msg/Float32 "{data: 0.5}"` | Required by rules for every shot (Event 3) and trade (Event 4) |
| J14 | Field footage: front + rear camera video of the rope / black lines, posts and an opponent-sized robot, pavement + grass | Camera rope/line detection |
| J8 | Watchdog on the ground: drive, stop sending commands, car must coast to a stop (wheels-up J16: throttle 0 after 0.4-0.9 s, status resolution 0.5 s) | Before any autonomous drive |
| J9 | First Nav2 goals: 3 m straight, then with a box in the way | MPPI + global replanning on the real car |
| J10 | EKF square drive back to start mark, pavement + grass (after EKF) | EKF validation |

## Done (last 10)

| Owner | Task | Commit |
|---|---|---|
| Codex | MPPI simulation tuning: selected profile, 28/28 repeated grass/pavement cases PASS with final resting-pose, timing and zero-contact gates; truth localization, real-car/EKF transfer pending | bc6806c |
| Codex | Measured camera lens mounts/projection, saved scene/URDF, portable model, and tire-edge brake calculator (race_runner integration remains Open) | 429a5fc |
| Claude | `/drive/steer_mode` front/rear/4ws in base_node (single-axle kinematics, readback, reset on disarm); 26 tests | b374a1e |
| Johnny | J17 rear camera reseated, visible in dashboard; j4c IMU turn-hold test (no compass pull) | this commit |
| Codex | Separate WSL2 Ubuntu 26.04 / Lyrical runtime, clean dpkg, build/plugin/parameter audit and inactive bringup; installed Nav2 1.5.2 matches posted Pi J0 build dates; Jazzy untouched | a7137ea |
