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
| Codex | FW10 request status: IMU change superseded by j4c turn-hold result; only conditional servo-snap build remains J12/J13 | IMU portion dropped in newest shared decision (no compass pull). No MATLAB executable/installation/original R2026a build tree here; servo-only firmware requires the MATLAB machine after J12, no flashing performed. |
| Codex | Event 2 real course: run native race at course_length 28.84 m, grade 6.0 deg (10 ft rise), speed_fraction 0.25/0.5/1.0; report turnaround stop vs tape (uphill coast is shorter -> creep), uphill creep at 0.15 m/s request (15 % min duty may stall on 6 deg), downhill return coast after FINISH (no active brake) | Requested by Claude for Johnny's demo 2026-12-02 (today). Field: 19 tiles x 59.5-60 in, 10 ft rise. Real-car launch: robot_bringup race_car.launch.py + johnny/race/race_go.py (2857302). Findings feed today's speed_fraction steps. |
| Claude | Include optional referee_start_s in game_adapter observations, using the same ROS-clock start stamp as relative track seen values | Requested by Codex, 2026-12-01. Event adapter accepts this field; prevents freshly received tracks appearing a frame in the future because start was latched on receipt. Existing senders remain compatible. See robot_navigation/EVENTS.md. |
| Claude | Update STRATEGY Trading Post reverse wording after user clarification and controlled-departure validation | Requested by Codex, 2026-12-02. User confirmed0.25m is retunable strategy target. Source-derived0.80m target/0.85m physical audit plus controlled forward quarter-turn, native12/12 clearancePASS; full ROS test pending. See TRADER_DEPARTURE.md and newest notes; do not retain old "never more" as a hard rule. |
| Claude | Confirm low-speed realization for docking/controlled departure versus DriveModel min_moving_throttle | Requested by Codex, 2026-12-02. Actual DriveModel.throttle_for(0.08) returns15% minimum; speed_for(0.15) interpolates0.216m/s grass/0.234 pavement, not0.08. Physical low-duty map is unmeasured. Native sim treats0.08 as velocity target; confirm calibration/feedback control before transferring these maneuvers. No hardware source edited. |
| Claude | Review HeadingHold residual lateral drift and release/coast reset using native J6=0.21 s bench | Requested by Codex, 2026-12-01. Actual class, +/-31 deg/5m, forward/reverse, full-speed step: lateral ~0.181 m over5.43m vs baseline1.57m; yaw~0.66deg at release ->2.4deg stopped as zero request resets hold/centres steering. reports/heading_bench.json. Full-step stress excludes base throttle ramp; no hardware source edited. |
| Claude | Investigate native race-frame false tape from a transverse concrete-tile joint | Requested by Codex, 2026-12-01. reports/race_front.png: LaneDetector reports 0.95 m, true turn tape 3.83 m; rear error ~0.09 m. See simulation/coppeliasim/reports/race_camera_detector.json and RACE.md. Thin joints retained as a realistic ambiguity; no perception edits by Codex. |
| Claude | Check lane.py ground_to_pixel pitch sign against ground_points; add exact inverse round-trip regression | Requested by Codex, 2026-12-01: native 1/2 m camera markers expose opposite pitch signs in the synthetic projection helper; see newest SHARED_NOTES. Detector ground_points left unchanged. |
| Claude | Fallback: take over Events 3/4 (Evader, Hunter, Trading Post state machines; pursuit, hiding, docking, scoring) on sim/dev if Codex hits its weekly usage limit | Requested by Johnny, 2026-12-01. Not started; Codex keeps these rows until it stops. Codex: before nearing the limit, commit and push everything (no untracked work) and append a "Codex handoff" note to SHARED_NOTES.md: done / half-done / next step, exact commands to build and run the sim tests, known failures, chosen MPPI candidate. Claude then claims the Events 3/4 rows and continues from that note. |

## In progress

| Owner | Task | Branch | Folders | Started |
|---|---|---|---|---|
| Codex | Event 2 race course: refresh mounted cameras to measured J19 geometry/intrinsics; retain 1.524 m lanes, parameter grade, tapes, ground-truth lane stream and steering modes; rerun native acceptance | sim/dev | simulation/coppeliasim, robot_description, robot_navigation; existing implementation 5153040 retained | 2026-12-02 |
| Codex | Event 2 race_runner: apply newest 0.20 m beyond-far-edge crossing decision, refresh tests and run evidence; retain wall-clock real-car launch | sim/dev | robot_navigation, simulation/coppeliasim; existing implementation 35189ac retained | 2026-12-02 |
| Claude | Event 2 lane + tape detector: code + offline tests done (b374a1e). Night 2026-12-02: tile seams not detected (conf 0). Course-frame tuning handed to Johnny's teammate's Codex (sim/dev, authorised by Johnny); Claude does not edit robot_perception/lane.py meanwhile | johnny/dev | robot_perception, johnny/cameras | 2026-12-01 |
| Codex | Events 3/4: pursuit (tag), hiding, docking, scoring behaviours | sim/dev | robot_navigation, simulation/coppeliasim. Evader and Hunter each 2/2 oracle PASS. Trader def913a fixed the post_1 replay (two realignments to zero). Both full seeds traded four and exited; seed 2 passed. Seed 1 used 1.824 m reverse into post_4 vs 1.60 m limit. Test inward capture on that approach. | 2026-12-01 |
| Codex | Implement Evader, Hunter and Trading Post state machines from `docs/STRATEGY.md` in sim (`sim/dev`) | sim/dev | robot_navigation, simulation/coppeliasim. Evader and Hunter each 2/2 oracle PASS. Trader def913a fixed the post_1 replay (two realignments to zero). Both full seeds traded four and exited; seed 2 passed. Seed 1 used 1.824 m reverse into post_4 vs 1.60 m limit. Test inward capture on that approach. | 2026-12-01 |


## Waiting on Johnny (in-person / Pi)

| # | Test | Unblocks |
|---|---|---|
| J21 | Course frames: car on the race lane, cameras running, `python3 ~/ETE-4851-Project/johnny/race/capture_lane_frames.py --tag start_centre` (also start_left03, mid_ramp, before_tape, bottom_rear); commit + push johnny/race/frames | Lane detector tuning for tile seams (Codex prompt series) |
| J20 | Lane footage: on the race tiles (or two black tape lines 1.524 m apart on a floor), `ros2 launch robot_perception lane.launch.py debug:=true`, push the car slowly centred, then 0.3 m off-centre, then angled ~10 deg; save a few front + rear frames | Lane detector tuning (dark threshold, false-lane rejection) |
| J18 | **Before Friday:** tug-of-war bench + luggage-scale pull test with the 50:1 motors (STRATEGY.md 0A, NEXT_TESTS.md step 0) | Event 1 duty and ballast choice |
| J11 | Beeper: buzzer on Pi GPIO17 (physical pin 11) through a transistor/logic MOSFET, 10 k pull-down; then `ros2 launch robot_bringup game_car.launch.py beeper_dry_run:=false` and `ros2 topic pub --once /beep std_msgs/msg/Float32 "{data: 0.5}"` | Required by rules for every shot (Event 3) and trade (Event 4) |
| J14 | Field footage: front + rear camera video of the rope / black lines, posts and an opponent-sized robot, pavement + grass | Camera rope/line detection |
| J8 | Watchdog on the ground: drive, stop sending commands, car must coast to a stop (wheels-up J16: throttle 0 after 0.4-0.9 s, status resolution 0.5 s) | Before any autonomous drive |
| J9 | First Nav2 goals: 3 m straight, then with a box in the way | MPPI + global replanning on the real car |
| J10 | EKF square drive back to start mark, pavement + grass (after EKF) | EKF validation |

## Done (last 10)

| Owner | Task | Commit |
|---|---|---|
| James/Claude | `johnny/tug_of_war/high_school_demo.py`: tug.py with demo defaults (100 % for 5 s after a 5 s countdown, rear axle steers, front servo centred); tug.py gains `--steer-mode rear`; 8/8 tests on both files; 7 real-car 100 % practice pulls logged (see notes) | this commit |
| James/Claude | Event 1 tug.py: front axle steers only, rear servo held centred (`--steer-mode front` default, `4ws` optional; re-applied every frame so a fault/re-arm cannot unlock it); 7/7 tests | 3468737 |
| Johnny/Claude | Event 2 first real-car runs, blind (IMU heading hold + odometry): 50 % 75.8 s, 100 % 37.8 s, both complete; reverse-leg weave + right drift seen | 43b673d |
| Johnny | J12 servo ground: no steering shift at 100 % launch up the ramp; closed until further notice. J13/FW10 servo-snap firmware not needed | this commit |
| Johnny/Claude | J19 both cameras: fy 499 / fx 440 (non-square pixels), tilt front 10.7 / rear 7.5 deg; front = LiDAR end relabel; S1 = physical rear mapped | d461b04, 42c447b |
| Codex | Full-match evaluation N=2/role: Hunter2/2, Evader1/2 (reverse-cover collision retained), Trader4 trades+exit2/2 but strict-cap0/2; score/time/OOB/contact and serial timing repeat report | 583bd3f |
| Codex | Measured front/rear camera + field rope/black-tape rendering audit: 14/14 native field checks, both images inspected; race rendering/stream proof retained; J19/J14 physical calibration/appearance pending | 1c5adb3 |
| Codex | EKF/heading replay bench: actual real-car Replay + unchanged robot_localization config, 13/13 real/native replays PASS; 8-case native heading-hold quality failures and slip rejection measured, Claude follow-up recorded | 9431bc2 |
| Codex | Wall-clock event_runner + simulator-free car launch; all Nav2 active, clock parameters false, single command authority, explicit start/heartbeat/reset host-side PASS; no hardware test | 79c24df |
| Codex | MPPI simulation tuning: selected profile, 28/28 repeated grass/pavement cases PASS with final resting-pose, timing and zero-contact gates; truth localization, real-car/EKF transfer pending | bc6806c |
