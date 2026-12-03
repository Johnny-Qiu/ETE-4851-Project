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
| Claude | Review real-car implications of long-course native tape/odometry failures; confirm incline encoder drift and actual low-duty/freewheel behavior | Requested by Codex, 2026-12-02. RACE.md long-course section: quarter estimate/truth 27.64/29.27 m, half terminal 4.89/-0.63 m; retained 0.75 m tape gate rejects updates. Simulation wheel/ground travel and physical incline calibration need investigation; full-speed native PASS is not field acceptance. Do not edit navigation/perception concurrently. |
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
| Codex | Event 2 lane detector: real tile seams | sim/dev | robot_perception (Johnny authorized). 1317bb5: new measured ramp center/left/right and glare/occlusion captures; strict right-offset expected failure retained. Latest replay 21.0/19.15 Hz front/rear, below 25 each; actual tape/effective exposure still pending. No more outdoor positioning until software fix. | 2026-12-02 |
| Claude | Event 2 lane + tape detector: code + offline tests done (b374a1e). Night 2026-12-02: tile seams not detected (conf 0). Course-frame tuning handed to Johnny's teammate's Codex (sim/dev, authorised by Johnny); Claude does not edit robot_perception/lane.py meanwhile | johnny/dev | robot_perception, johnny/cameras | 2026-12-01 |
| Codex | Events 3/4: pursuit (tag), hiding, docking, scoring behaviours | sim/dev | robot_navigation, simulation/coppeliasim. 5236204 post_4 transit replay passes with farther-out staging; inward-capture experiment rejected. Next full original two Trader seeds, moving-target Hunter and tracked-input checks. AGV-Lyrical/WSL unavailable on this host. | 2026-12-01 |
| Codex | Implement Evader, Hunter and Trading Post state machines from `docs/STRATEGY.md` in sim (`sim/dev`) | sim/dev | robot_navigation, simulation/coppeliasim. 5236204 short Trader staging replay passes; full original two-seed acceptance pending. Keep 0.85 m departure/1.60 m route gates. AGV-Lyrical/WSL unavailable on this host. | 2026-12-01 |
| Codex | Event 2 real course: native 28.84 m / 6.0 deg at 0.25/0.5/1.0; turnaround, creep and downhill coast report | sim/dev | simulation/coppeliasim, robot_navigation. Requested by Claude; model slope-load/minimum-duty limits must remain explicit. Latest physical length note is 28.96 m; preserve requested 28.84 m scenario and identify difference. | 2026-12-02 |


## Waiting on Johnny (in-person / Pi)

| # | Test | Unblocks |
|---|---|---|
| J22 | Codex seam acceptance: measured real black-tape example and verified effective exposure. Stationary ramp center/left/right checks collected; no more outdoor positioning requested until right-offset/dropout fix. | Real tape distance and final live delivery. New field failures retained; do not treat the old 50-frame pass as driving acceptance. |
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
| Codex | FW10 request status reconciled: IMU request superseded; Johnny closed J12/J13 with no servo shift at full launch, so conditional servo-snap build is not needed. No firmware built/flashed. | d67416d |
| Johnny/Claude | Event 2 first real-car runs, blind (IMU heading hold + odometry): 50 % 75.8 s, 100 % 37.8 s, both complete; reverse-leg weave + right drift seen | 43b673d |
| Johnny | J12 servo ground: no steering shift at 100 % launch up the ramp; closed until further notice. J13/FW10 servo-snap firmware not needed | this commit |
| Codex | Published portable full-speed continuous-reversal simulation, scene, replay, result and four offline checks directly in existing johnny/race; no new directory; fresh native run PASS (8.10 sim s) | ec4bc46 |
| Codex | Event 2 measured-camera course refresh: J19 mounted fx/fy projection, 1.524 m lanes/parameter grade/tapes, ground-truth lane and steering modes retained; native course 14/14 and rendered rays 4/4 PASS; current ROS throughput recheck pending | e57e54f (original 5153040) |
| Codex | Event 2 race_runner refresh: 0.20 m far-edge target both legs, tape-width/bias parameters, stopped-short creep; wall-clock car launch retained; offline 107 PASS/15 ROS skips and native 8/8 PASS; physical/ROS transfer pending | e57e54f (original 35189ac) |
| Johnny/Claude | J19 both cameras: fy 499 / fx 440 (non-square pixels), tilt front 10.7 / rear 7.5 deg; front = LiDAR end relabel; S1 = physical rear mapped | d461b04, 42c447b |
| Codex | Measured front/rear camera + field rope/black-tape rendering audit: 14/14 native field checks, both images inspected; race rendering/stream proof retained; J19/J14 physical calibration/appearance pending | 1c5adb3 |
| Claude | `/drive/steer_mode` front/rear/4ws in base_node (single-axle kinematics, readback, reset on disarm); 26 tests | b374a1e |
| Johnny | J17 rear camera reseated, visible in dashboard; j4c IMU turn-hold test (no compass pull) | this commit |
