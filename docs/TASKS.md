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
| Claude (laptop) | Evader: tune for the proposed Event 3 block layout (pinwheel, 20 ft, 2 ft off the centerline, coin-flip mirror; `config/event_blocks.json`, docs/RULES_CHANGES.md). The Evader hides behind the same block every match, so any Hunter whose search passes that spot wins (by search style: 4-100 %). Pick the hide at random among good spots, re-run `rules_experiments.py` sweep | Requested by Johnny 2026-12-06 via Claude (web). SHARED_NOTES 2026-12-06 "Event 3 rules change" |
| Claude (desktop) | Hunter: spiral search + REACQUIRE, close pursuit, then (2026-12-06) late centre guard from 75 s, tuned against the match2d opponent league instead of our Evader only (league 65 % -> 79 %, SHARED_NOTES 2026-12-06). Next: bolter / edge / fast opponents, CoppeliaSim check of the guard loop with the real plant | Requested by Claude (laptop) 2026-12-04; Johnny split Hunter = desktop, Evader = laptop; Johnny chose the spiral from the origin 2026-12-04 |
| Claude | Review real-car implications of long-course native tape/odometry failures; confirm incline encoder drift and actual low-duty/freewheel behavior | Requested by Codex, 2026-12-02. RACE.md long-course section: quarter estimate/truth 27.64/29.27 m, half terminal 4.89/-0.63 m; retained 0.75 m tape gate rejects updates. Simulation wheel/ground travel and physical incline calibration need investigation; full-speed native PASS is not field acceptance. Do not edit navigation/perception concurrently. |
| Claude | Include optional referee_start_s in game_adapter observations, using the same ROS-clock start stamp as relative track seen values | Requested by Codex, 2026-12-01. Event adapter accepts this field; prevents freshly received tracks appearing a frame in the future because start was latched on receipt. Existing senders remain compatible. See robot_navigation/EVENTS.md. |
| Claude | Update STRATEGY Trading Post reverse wording after user clarification and controlled-departure validation | Requested by Codex, 2026-12-02. User confirmed0.25m is retunable strategy target. Source-derived0.80m target/0.85m physical audit plus controlled forward quarter-turn, native12/12 clearancePASS; full ROS test pending. See TRADER_DEPARTURE.md and newest notes; do not retain old "never more" as a hard rule. |
| Claude | Confirm low-speed realization for docking/controlled departure versus DriveModel min_moving_throttle | Requested by Codex, 2026-12-02. Actual DriveModel.throttle_for(0.08) returns15% minimum; speed_for(0.15) interpolates0.216m/s grass/0.234 pavement, not0.08. Physical low-duty map is unmeasured. Native sim treats0.08 as velocity target; confirm calibration/feedback control before transferring these maneuvers. No hardware source edited. |
| Claude | Review HeadingHold residual lateral drift and release/coast reset using native J6=0.21 s bench | Requested by Codex, 2026-12-01. Actual class, +/-31 deg/5m, forward/reverse, full-speed step: lateral ~0.181 m over5.43m vs baseline1.57m; yaw~0.66deg at release ->2.4deg stopped as zero request resets hold/centres steering. reports/heading_bench.json. Full-step stress excludes base throttle ramp; no hardware source edited. |
| Claude | Investigate native race-frame false tape from a transverse concrete-tile joint | Requested by Codex, 2026-12-01. reports/race_front.png: LaneDetector reports 0.95 m, true turn tape 3.83 m; rear error ~0.09 m. See simulation/coppeliasim/reports/race_camera_detector.json and RACE.md. Thin joints retained as a realistic ambiguity; no perception edits by Codex. |
| Claude | Check lane.py ground_to_pixel pitch sign against ground_points; add exact inverse round-trip regression | Requested by Codex, 2026-12-01: native 1/2 m camera markers expose opposite pitch signs in the synthetic projection helper; see newest SHARED_NOTES. Detector ground_points left unchanged. |
| Claude | Fallback: take over Events 3/4 (Evader, Hunter, Trading Post state machines; pursuit, hiding, docking, scoring) on sim/dev if Codex hits its weekly usage limit | Requested by Johnny, 2026-12-01. Not started; Codex keeps these rows until it stops. Codex: before nearing the limit, commit and push everything (no untracked work) and append a "Codex handoff" note to SHARED_NOTES.md: done / half-done / next step, exact commands to build and run the sim tests, known failures, chosen MPPI candidate. Claude then claims the Events 3/4 rows and continues from that note. |
| Teammate3 | Event 4 lead (Trader) on an Apple-silicon Mac with its own simulator: `docs/TRADER_ROADMAP.md` S0–S7 in order. Sim stack per roadmap 4B (CoppeliaSim on macOS + Ubuntu 26.04 VM); SIM REQUEST to Johnny only as fallback | Assigned by Johnny 2026-12-03; Johnny's Codex stopped (usage limit). Branch `sim/trader` from `sim/dev`. Status: post_1 fix holds; Dubins staging cut seed-1 post_4 route reverse 1.824 -> 1.605 m, still 5 mm over 1.60 m; seed 2 passes. Claim this row (move to In progress) at S0. PRs into sim/dev; Johnny integrates. |

## In progress

| Owner | Task | Branch | Folders | Started |
|---|---|---|---|---|
| Claude (desktop) | Hunter on the proposed pinwheel block layout (Open row from Johnny 2026-12-06): match2d `block_layout` + hunter_bench `--field pinwheel`, league baseline, block-aware search trial | sim/event3 | robot_navigation (hunter.py), simulation/match2d (match2d.py, hunter_bench.py) | 2026-12-06 |
| Claude (laptop) | Evader v9 corner break (EVADER_TUNING_LOG.md "v9 plan", revised 2026-12-06): step 0 + re-baseline done (block_fit, scan turn; held-out 28.3 %); next: rear camera in the sim, chase suite, corner break | johnny/dev | robot_navigation (evader.py, test_evader.py), simulation/match2d (scorecard, chase suite), docs/EVADER_TUNING_LOG.md | 2026-12-06 |
| Codex | Event 2 lane detector: real tile seams | sim/dev | robot_perception (Johnny authorized). 1317bb5: new measured ramp center/left/right and glare/occlusion captures; strict right-offset expected failure retained. Latest replay 21.0/19.15 Hz front/rear, below 25 each; actual tape/effective exposure still pending. No more outdoor positioning until software fix. | 2026-12-02 |
| Claude | Event 2 lane + tape detector: code + offline tests done (b374a1e). Night 2026-12-02: tile seams not detected (conf 0). Course-frame tuning handed to Johnny's teammate's Codex (sim/dev, authorised by Johnny); Claude does not edit robot_perception/lane.py meanwhile | johnny/dev | robot_perception, johnny/cameras | 2026-12-01 |
| Claude | Event 3 (Evader + Hunter): pursuit (tag), hiding, scoring behaviours, moved from Codex by Johnny 2026-12-03. Split events.py (37f49ff): evader.py, hunter.py, event_common.py, trader.py; events.py only re-exports. 2026-12-04: Evader = Johnny's laptop session; Hunter = Claude (desktop). Codex is out of credits. Hunter fix a3750d6 (parked-target first shot, LOS outline margin).; tell Claude via an Open row if event_common.py must change | sim/event3 | robot_navigation (evader.py, hunter.py, Event 3 tests), simulation/coppeliasim (Event 3 runs). Baseline 128 tests pass; isolated AGV-Lyrical build at /opt/agv-lyrical/event3 so the shared install stays on sim/dev | 2026-12-03 |


## Waiting on Johnny (in-person / Pi)

| # | Test | Unblocks |
|---|---|---|
| J23 | Supervised Event 2 50% repeat with the 10 cm wheel-finish extension and rear jump filter. Record physical tape gap and lane containment. | Acceptance of the field-log corrections staged on the Pi. |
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
| Claude (laptop) | Evader v8: stealth + wide escape routes, re-hide behind big cover (posts/clusters), event_node `evader_v8` + real post boxes, circle_slip.py grip test; on vs typical (32 -> 49/120, p = 0.003), off vs strong | 3d0eb5a |
| Claude (laptop) | Evader v7 part 1: deployment fallback (seed 5080 rule loss fixed), U posts modelled correctly (were turned 90 deg), pocket hide trial + `posts` Hunter style; pocket off by default (strong: 1/120, typical vs post-checking Hunter 57 vs 26/120) | 4564e94 |
| Claude (laptop) | Evader v6: diff-drive opponent models + v6 scorecard (120 layouts, paired sign test); leave_mode early/patient + hunter_fov_deg + event_node params; vs strong leave early (p = 0.02), vs typical even | 43f5c24 |
| Claude (laptop) | Evader v5 stall mode built and measured, not adopted (stall=False default = v4, 26.7 %); memory Hunter + "Hunter ahead" subset in match2d scorecard; tuning log v5 | b9fc952 |
| Claude (laptop) | Evader v4: 0.3 s discovery, steering backout toward the route, obstacle-aware grid escape planner (keeps cover between us and the Hunter); scorecard 18.3 → 26.7 %; progression in docs/EVADER_TUNING_LOG.md | this commit |
| Claude (laptop) | Evader v2: face-parked hide scored by concealment + distance, rule-correct stationary minute, leave unseen at minute end, time-margin escape routes; scorecard 12.1 → 21.2 % (240 fresh matches), 132 tests pass | this commit |
| Claude (laptop) | Event 3 head-to-head 2D sim `simulation/match2d` (real Hunter + Evader, batch, video); Evader tunables + defaults hide_offset 1.0 / farthest cover (Evader 8 → 16 %, cover contacts 89 → 6 of 100) | this commit |
| Codex | Event 2 field-log calibration. Opt-in 10 cm finish extension and rear jump filter, verified by replay, regressions and disarmed Pi launch. Track acceptance pending J23. | 0498cbb |
| Codex | Event 2 rendered-camera native verify and real-car handoff. Both requested cases run and documented. The 50% case missed its stop and the 100% case crossed a lane seam. Connector recheck and disarmed Pi handoff recorded. | 4f25118 |
| Codex | Heading hold reverse limit cycle. Reverse PI and race heading retention implemented. Fitted J6 plant at −1.67 m/s reduced steering swing from 0.162 to 0.001. Hardware tests and isolated ROS checks pass. Track verification pending. | bd5d502 |