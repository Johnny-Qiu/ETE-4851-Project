# Friday match-day runbook (Events 1-4)

Written 2026-12-09 from the code on johnny/dev. Every command below is checked against the launch files by
`johnny/diagnostics/test_friday_runbook.py`, so if a launch argument is renamed that test fails. Source of each value in
brackets. Pi shell = ROS sourced (`source /opt/ros/lyrical/setup.bash && source ~/ETE-4851-Project/ros2_ws/install/setup.bash`).

## 0. Pre-heat (15 min before the first heat, car on the stand, DISARMED)

1. Code: `cd ~/ETE-4851-Project && git checkout johnny/dev && git pull && git log -1 --oneline` (say the hash out loud), then
   `cd ros2_ws && colcon build --packages-select robot_description robot_navigation robot_hardware robot_perception robot_bringup`
   [TASKS J24]. Build prints no error. Buzzer needs `which gpioset` (else `sudo apt install gpiod`) [beeper_node.py].
2. Battery: `python3 ~/ETE-4851-Project/johnny/diagnostics/ups_status.py` shows a charged pack [ups_status.py].
3. Sensors up: `NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh` (cameras + LiDAR, serial port left free for
   the ROS base node), then `python3 ~/ETE-4851-Project/johnny/diagnostics/sensor_bringup.py` = PASS lines for LiDAR and both
   cameras [sensor_bringup.py]. Use plain `bash ~/ETE-4851-Project/johnny/start_all.sh` instead if you start Events 1-3
   from the dashboard (it releases and reopens the port itself) [event_runner.py].
4. Before every Event 3 / 4 heat, car already on its start pose: `python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 150`
   until it prints **READY** (never arms) [game_go.py] (the dashboard cards do this for you and show READY in the log). Not READY = do not GO; read the FAIL line.

## 1. Event 1: tug of war

- Dashboard card "1. Tug of war", Pull power 100: **Start arms and pulls at once**, Stop = disarm [event_runner.py EVENTS['tug']].
- By hand: `bash ~/ETE-4851-Project/johnny/stop_all.sh` (the dashboard must not hold the serial port), then
  `python3 ~/ETE-4851-Project/johnny/tug_of_war/high_school_demo.py` (pulls at once, rope end = physical rear locked,
  front steers). Stop = Ctrl+C [high_school_demo.py]. Start pose: pointing along the pull, rope attached.

## 2. Event 2: speed race

- Dashboard card "2. Speed race": Course length 28.96 m, Speed fraction 0.5, **Lane filter true** (default since 2026-12-09, the
  C5 Friday mode, daylight only); Start brings the stack up DISARMED, stage the car on the start line pointing up the lane,
  **GO - race** (runs race_go.py, 90 s limit), Stop = disarm [event_runner.py]. Lane filter false = the older 12-03 race.
- The same thing by hand (J32; start cameras with `NO_DASHBOARD=1 NO_LIDAR=1 bash ~/ETE-4851-Project/johnny/start_all.sh`):

```
ros2 launch robot_bringup race_car.launch.py course_length_m:=28.96 speed_fraction:=0.5 lane_filter:=true finish_odom_extension_m:=0.10 filter_rear_lane_jumps:=true lane_lookahead_per_mps:=1.4
python3 ~/ETE-4851-Project/johnny/race/race_go.py --check
python3 ~/ETE-4851-Project/johnny/race/race_go.py
```

  `--check` never arms. GO = the last line; Ctrl+C = disarm at any time. Logs `~/test_logs/race_<time>.csv/.json` [race_go.py].

## 3. Event 3: Evader / Hunter (dashboard card "3. Evader / Hunter")

Car on the field origin facing the heading you enter (the EKF starts at zero there), then Start, wait for READY in the log
(simple ~15 s), **GO - referee start** at the referee signal, Stop = disarm [event_runner.py EVENTS['event3']].

| Setting | Evader | Hunter | Source |
|---|---|---|---|
| Role / Controller | evader / simple | hunter / simple | event_runner.py; simple 12/12 vs MPPI 5/12 (TASKS J30) |
| Evader vs | typical (every team, also the strong stereo-camera robot) | n/a | evader.py EVADER_PROFILES, TASKS J29 |
| Max speed (0 = role default) | **1.5** (FLEE 1.5, deploy 1.0; J31 confirms on grass) | **1.6** (Johnny 12-10; 1.2 if J44 fails at 1.6) | event_runner.py, events.launch.py follower_max_speed |
| Hunter LiDAR tracker reach | n/a | 12 (needs J36) | event_runner.py hunter_tracker_m |
| Blocks | coin flip, ccw or cw as announced | same | event_runner.py |

By hand (three terminals, same as the dashboard; `start_yaw` is radians, 0 = facing +x):

```
ros2 launch robot_bringup car.launch.py surface:=grass
ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false
ros2 launch robot_navigation events_car.launch.py role:=evader block_layout:=ccw controller:=simple max_speed:=1.5 evader_profile:=typical
ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24
ros2 launch robot_navigation events_car.launch.py role:=hunter block_layout:=ccw controller:=simple max_speed:=1.6
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go
```

(Lines 3 and 4-5 are alternatives: Evader uses the plain game_car line, Hunter the tracker line.) `--go` arms and starts the game;
Ctrl+C = /game/reset + disarm. Hunter: car stands still for the 60 s deployment minute.

## 4. Event 4: Trader (dashboard card "4. Trader (J38 pending)")

Car on its start pose, then Start (stack up DISARMED, waits for READY), **GO - referee start**, Stop = disarm [event_runner.py
EVENTS['trader']]. Card settings: start x / y / heading (default 0, 0, 0: **confirm the field start with Johnny**), LiDAR safety
`creep` (default, 0.10 m/s through the reflex) or `off` (only if J38 says creep fails), and Known blocks layout `none` / `proposal`
(see below). The card runs exactly the lines below
(`test_friday_runbook.py` compares them); its log is `~/logs/event_trader.log`. `post_localize:=true` is required for Event 4
(odometry only = 0/40 in sim) [game_car.launch.py]; `safety_creep_mps:=0.10` lets the reflex pass dock speeds, log line
`safety True (creep 0.10 m/s)` [car.launch.py].

**Crab dodge: OFF until its gate passes** (T2 review faults + paired car-clock bench, docs/FRIDAY_CARD.md O9; Johnny wants it
ON if it passes). Card setting Crab dodge `on` (default `off`) adds `allow_crab:=true` to car.launch
and `trader_crab_dodge:=true` to the Trader line: on a routed leg the follower crab-sidesteps (same-phase steering, heading
held by base_node's crab_hold, at most 15.8 deg off the heading) past (1) a slower robot ahead going our way or (2) an oncoming
robot, never before 20 s, never within 3.5 m of a post or staging point, never in a docking lane, and hands back after a reflex
stop [robot_navigation/pass_planner.py CrabDodge, FRIDAY_V5 = trader2d `fri_pass_v5`; goal_follower.py; event_node.py
allow_crab_nav]. **Kill switch: Crab dodge `off`** (by hand: drop both args; the launch default is off). By hand with it on:
add `allow_crab:=true` to the car.launch line and `trader_crab_dodge:=true` to the events_car line below. Log: the
`/goal_follower/status` JSON gains `crab_vy` and `dodge` (IDLE / OUT / ABREAST / RETURN).

**Stuck-post attempt: ON (card setting `on`, default; `TRADER_BLOCKED_CLOSE=0.1` in front of the Trader line; code default off).** Johnny's rule: a robot stuck in a post and not moving: go close, beep, move on. When the 25 s busy-post wait ends and the robot in the opening has not moved more than 0.1 m for 20 s, the Trader drives to staging, creeps in at 0.1 m/s, beeps 0.5 s at 0.35 m (or at the first LiDAR reflex stop), then leaves as after a trade and goes on to its next post (not a trade: blocked_attempt_not_trade). A robot that moves keeps the old reorder. trader2d stuck-post bench (johnny/test_logs/2026-12-10_stuck_post/, one robot parked in each post x seeds 0-9 + a moving rival): attempt + 3 trades + exit 0/40 today (40 timeouts) -> 40/40, attempt median 121 s (30/40 by 180 s; the other 10 are the stuck post already last in the plan, ~185-190 s), exit median 209 s, no new contacts. **Kill switch: Stuck-post attempt `off`** (by hand: drop the `TRADER_BLOCKED_CLOSE=0.1` prefix).

**Exit by 3:00: ON (card setting `on`, default; `TRADER_EXIT_BY=180` in front of the Trader line; code default off).** The heat is 3:00 and the car's Trader had no clock: it docked all four posts and exited at ~201 s in trader2d traffic heats (no finish). With it, before each next post the Trader adds the drive there, one trade (18 s) and the drive to the nearest exit (at 0.7 x speed); if that ends after 175 s it skips the remaining posts and exits. A dock already started is finished. Score = time + unvisited posts x penalty, so 3 trades + exit scores. trader2d Friday line, traffic, 80 seeds (johnny/test_logs/2026-12-10_heat_budget/): exit by 180 s 0/80 -> 80/80, median exit 201 -> 159 s with 3 trades, same contacts. The clock is seconds since GO: if the referee starts the heat clock before our GO, lower the value by the difference. **Kill switch: Exit by 3:00 `off`** (by hand: drop the `TRADER_EXIT_BY=180` prefix).

**Blocks:** set Known blocks layout to the organisers' announced layout **if it matches one** (today only `proposal`, from
`config/event4_blocks.json` = docs/RULES_CHANGES.md); otherwise leave `none` (= the Trader is not told, today's car behaviour). It
adds `trader_block_layout:=proposal` to the Trader line, and the Trader keeps its prestage waypoints and departure clear of those
blocks. Evidence: every trader2d run behind the numbers in this runbook knew the proposal blocks (`blocks='proposal'`,
`tell_trader_blocks=True` are the defaults in simulation/trader2d/trader2d.py): traffic seeds 0-39 38/40 four trades + exit
(docs/TRADER_ROADMAP.md car_creep table) and held-out seeds 100-199 99/100 (johnny/event4/test_logs/2026-12-09_event4_localization/README.md,
`fri`). No run measured the car blind of the blocks on this stack, and none on a layout other than `proposal`. With the proposal
layout the by-hand Trader line is:

```
TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple trader_block_layout:=proposal
```

**If the announced layout is not `proposal`, or unknown: pick `none`.** The 12-09 sweep (johnny/test_logs/2026-12-09_trader2d_block_risk/,
`fri`, seeds 0-39, traffic on and off, paired vs proposal-told) lost nothing in any arm: Trader blind or told the wrong layout, with the
blocks physically at proposal, 2 m nearer the centre, or on the diagonals: 4 trades + exit 40/40 every time, 0 own contacts, 0 timeouts,
p = 1.0. So the setting is low stakes while the blocks sit well away from the posts; `none` never invents a block that is not there.
Only choose `proposal` when the organisers' layout is the proposal. Untested: blocks right beside a post (a blind Trader hit one in the
stress seed 14 of test_trader2d, DEPART_PULL): if the announced layout puts a block near a post, tell Johnny before the heat.

**Backup if the dashboard misbehaves: the same stack by hand, four terminals** (start pose = where the car stands when `game_car`
starts), everything also into one log file:

```
L=~/logs/event_trader.log
ros2 launch robot_bringup car.launch.py surface:=grass safety_creep_mps:=0.10 2>&1 | tee $L
ros2 launch robot_bringup game_car.launch.py start_x:=0.0 start_y:=0.0 start_yaw:=0.0 post_localize:=true beeper_dry_run:=false 2>&1 | tee -a $L
TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple 2>&1 | tee -a $L
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 150 | tee -a $L
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go --max-s 190 | tee -a $L
```

`--check` until READY, then `--go` at the start; Ctrl+C = stop.

## 5. Friday defaults (what the code does without any override)

| Value | Where | Notes |
|---|---|---|
| Evader profile typical (v10), FLEE 1.5 m/s | evader.py, events.launch.py, event_runner.py | dashboard Max speed 0 sends 1.5 for the Evader, 1.6 for the Hunter. By hand `events_car` defaults to 1.0: type `max_speed:=1.5` |
| Hunter simple, tracker 12 m, 2 far points, field gate 15.24 | event_runner.py | code default of game_car is 8.0 / 3 / 0.0: the Hunter needs the three tracker args |
| Turn guard `post_fix_max_turn_rad_s` 0.2 | game_car.launch.py | ignore post fits while turning faster than this |
| PERCEPTION_WAIT_S 6 s, OCCUPIED_WAIT_S 25 s | trader.py | wait for a fresh tag / an occupied post before replanning |
| TRADER_EXIT_BY off in the code, **180 on the Friday Trader line** | trader.py, event_runner.py | heat clock: skip the rest and exit when one more trade will not fit by 3:00 (section 4) |
| TRADER_BLOCKED_CLOSE off in the code, **0.1 on the Friday Trader line** | trader.py, event_runner.py | stuck-post attempt (section 4); keep OCCUPIED_WAIT_S 25 s (12-10 bench: 8 / 15 s time out) |
| WAIT_CLEAR_M 3.0 m (on by default; `TRADER_WAIT_CLEAR=off` turns it off) | trader.py | a robot in our post or its lane: wait at the hold point ~3.3 m out, off its exit path (Johnny 2026-12-10; trader2d fri traffic struck runs 35 -> 16, passed 78 -> 80; car check J43) |
| Trader prestage heading 0.8 rad with controller simple | trader.py PRESTAGE_HEADING_SIMPLE_RAD | event_node.py picks it when controller is simple |
| `safety_creep_mps` 0.0, `post_localize` false, `TRADER_MIN_REQUEST` off | car.launch.py, game_car.launch.py, trader.py | **Event 4 must override the first two** (section 4) |

## 6. Decisions still waiting on grass tests, with the fallback for each

| Test | If it passes | If it fails |
|---|---|---|
| J31 follower speed 1.2 / 1.5 | 1.5 passes: leave the dashboard Max speed at 0 (= 1.5) | only 1.2 passes: type 1.2 in Max speed; 1.0 is a last resort (sim 0/12 at 1.0, 7/12 at 1.2, 10/12 at 1.5) |
| J32 lane filter weave | run section 2 as is | weave with a 2-3 s period: relaunch by hand with `lane_lookahead_per_mps:=1.7`; no weave fix: dashboard Lane filter = false (the 12-03 race) |
| J35 car moves at 0.08 m/s | Trader as typed | does not move: `TRADER_MIN_REQUEST=0.25 ros2 launch robot_navigation events_car.launch.py role:=trader` (sim 0/20 -> 17/20) |
| J36 tracker 12 m on grass | Hunter reach 12 | a, c fail: dashboard "Hunter LiDAR tracker reach" = 8 (hand-typed: drop the three tracker args) |
| J37 post fit on the new LiDAR | `python3 ~/ETE-4851-Project/johnny/event4/post_fit_check.py --ahead 2.00` prints PASS post_fit twice | no verified fallback: send ~/test_logs/postfit_<time>/scans.json to Claude before any Trader run |
| J38 dock with the creep | section 4 as is | creep fails: card LiDAR safety = off, by hand `ros2 launch robot_bringup car.launch.py surface:=grass safety:=false` (no LiDAR reflex, a marshal watches the back wall); map pose jumps: `post_localize:=false` by hand and report |

## 7. After each run: logs and the report

- Dashboard runs: `~/logs/event_tug.log`, `event_race.log`, `event_event3.log`, `event_trader.log` (settings + all output)
  [event_runner.py]; by hand the `tee` above writes the Event 4 one. `--go` also writes `~/logs/game_go_<date_time>.jsonl`; the simple follower
  writes `~/test_logs/goal_follower_<time>.csv`; the race writes `~/test_logs/race_<time>.csv/.json`.
- Report, paste the PASS/FAIL block to Claude [event_run_report.py]:

```
python3 ~/ETE-4851-Project/johnny/diagnostics/event_run_report.py --test J29 --out ~/logs/report_j29.txt
python3 ~/ETE-4851-Project/johnny/diagnostics/event_run_report.py --test J30 --out ~/logs/report_j30.txt
python3 ~/ETE-4851-Project/johnny/diagnostics/event_run_report.py --test J38 --event-log ~/logs/event_trader.log --out ~/logs/report_j38.txt
```

  (J29 = Evader, J30 = Hunter, J38 = Trader; the tag only picks which checks run, it works for the real heat too.)
