# Friday launch card (Fri 2026-12-11, 10:00; code freeze 10:00, moved from 07:00 by Johnny 05:55)

Typed commands for the Pi, branch `johnny/dev`. Details and logs: `docs/FRIDAY_RUNBOOK.md`. Where the two differ, this card has
the newer value. `[n]` = source, listed at the end. **`(O1)` etc. = not settled, see Open before using that line.**

## Run files: one command per event (Claude desktop, 2026-12-11 07:10)

Sensors first: `bash ~/ETE-4851-Project/johnny/stop_all.sh; NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh`.
Every Event 3/4 start file runs `johnny/match_preflight.sh` first: battery >= 30 % (else abort; `MATCH_FORCE=1` in front only on a charger/power bank), branch + commit, clears leftover `TRADER_*`, LiDAR + scan filter up.
Start files leave the car **DISARMED** and wait for READY. GO from your own ssh terminal; Ctrl+C there = reset + disarm.

| Event | Start (car on its mark) | GO |
|---|---|---|
| 1 High school (tug of war) | `python3 ~/ETE-4851-Project/johnny/tug_of_war/high_school_demo.py` (how-to: HIGH_SCHOOL_DEMO_HOWTO.txt) | in the program |
| 2 Speed race | the Event 2 lines below (T3 = `SPEED=0.8 LANE=true bash ~/start_race.sh`) | `python3 ~/ETE-4851-Project/johnny/race/race_go.py` |
| 3 Hunter | `E3_LAYOUT=ccw bash ~/ETE-4851-Project/johnny/event3/e3_start.sh hunter` | `bash ~/ETE-4851-Project/johnny/event3/e3_go.sh` |
| 3 Evader | `E3_LAYOUT=ccw bash ~/ETE-4851-Project/johnny/event3/e3_start.sh evader` | `bash ~/ETE-4851-Project/johnny/event3/e3_go.sh` |
| 4 Trader | `bash ~/ETE-4851-Project/johnny/event4/e4_start.sh X Y HEADING_DEG` | `bash ~/ETE-4851-Project/johnny/event4/e4_go.sh` |

- Event 3: `E3_LAYOUT` = the coin flip (`ccw` or `cw`). Car exactly on the field centre facing +x. Speed 1.2 (`E3_SPEED=1.6` only if J44 passes).
- Event 4: X Y = the assigned base in metres (field centre 0,0; posts at +-7.76, +-7.76), HEADING_DEG = degrees, 0 = facing +x. Settings and kill switches (`E4_LOCALIZE=false`, `E4_SAFETY=off`, `E4_EXIT_BY=off`, `E4_STUCK_CLOSE=off`, `E4_FILTER=off`) are in the file header.
  The e4 line differs from the Event 4 section below in two places, both from the 12-11 night grass runs: creep 0.15 (dock creep is 0.14 now) and `tracker_scan_topic:=/scan_filtered tracker_post_margin:=0.6`.
  Camera seed ON by default (8c22212): front camera post tag helps a failed LiDAR post fit; `E4_CAMERA=off` = LiDAR only. e4_start leaves the cameras FRONT ONLY: stop_all + start_all before Event 2.
  **No full Trader heat has run on the car yet** (J45: 11 docks, 0 beeps, last two fixes untested). One dock run with e4_start.sh before 10:00 if at all possible.

## Step 0, Thursday 10:00, once, BEFORE any `git pull` on the Pi

Wednesday night's crab settings (steering trims, crab angles) and logs exist **only on the Pi** [28]. Commit and push them first. Do not stash, reset or overwrite them.

## Before every match (2 minutes, DISARMED)

1. Wheel nuts tight [1], wheels straightened by hand [2].
   **Pi battery:** `python3 ~/ETE-4851-Project/johnny/diagnostics/ups_status.py`. **Do not start below 30 %** (the Pi died at 4 % on 12-11 05:54: a dead Pi mid-run can leave the motors in their last state).
   **Buzzer:** `ros2 topic pub --once /beep std_msgs/msg/Float32 "{data: 1.0}"` and hear it at the car (the pin 37 wire came off on 12-11; shots and trades only count if heard).
2. `cd ~/ETE-4851-Project && git status -sb && git log -1 --oneline`: `johnny/dev`, the frozen hash: `________` (fill in at 07:00).
3. `env | grep TRADER_` prints nothing. A leftover `TRADER_MIN_REQUEST` stops every dock short [3].
4. Dashboard off, sensors on (Event 2 uses its own line below):

```
bash ~/ETE-4851-Project/johnny/stop_all.sh
NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh
```

5. Put the car on its start pose **before** T1: odometry starts at zero there.
6. In every terminal: `source /opt/ros/lyrical/setup.bash && source ~/ETE-4851-Project/ros2_ws/install/setup.bash`
7. Start T1, T2, T3, then T4 `--check`. **Only GO after READY**, and only if its `TF map -> base_link` line shows the real start pose.
8. One person keeps a hand on Ctrl+C in T4 (= game reset + disarm). After the match, Ctrl+C T3, T2, T1.

## Event 2: speed race (daylight only [4]) (O3, O11)

**Run files (FINAL, 12-11 perfect run, fc59e5f):** terminal 1 `bash ~/ETE-4851-Project/johnny/race/race_start.sh`, terminal 2 `bash ~/ETE-4851-Project/johnny/race/race_run.sh` (check, Ctrl+C, then the race; run it again for a second heat). They run exactly the lines below. Kill switch: `RACE_LINE=1210 bash .../race_start.sh` (the 12-10 line). Logs: johnny/test_logs/2026-12-11_race_final/.

```
bash ~/ETE-4851-Project/johnny/stop_all.sh
NO_DASHBOARD=1 NO_LIDAR=1 bash ~/ETE-4851-Project/johnny/start_all.sh
ros2 launch robot_bringup race_car.launch.py course_length_m:=27.9 speed_fraction:=0.8 lane_filter:=true heading_fallback:=true tile_seams:=true target_overshoot_m:=0.0 use_confirmed_tape:=false debug:=false finish_odom_extension_m:=0.50 filter_rear_lane_jumps:=true lane_lookahead_per_mps:=1.4 lane_rear_uphill:=false race_steer_mode:=single
python3 ~/ETE-4851-Project/johnny/race/race_go.py --check
python3 ~/ETE-4851-Project/johnny/race/race_go.py
```

**FINAL (Johnny 12-11 ~09:10): course_length_m 27.9 = "the most perfect run"** (E1-only odometry reads ~2.5 % short: 28.08 overshot the top tape by 30 in, 27.6 stopped short). Stage the car the same way every time (front bumper at the start line). The bottom just coasts past the line (finish_odom_extension 0.50 makes sure it crosses).
**12-11 morning (Run B 08:47, the only full run today): DONE 45.4 s at 0.8**, front axle uphill / rear on the return (`race_steer_mode:=single`) and the rear camera ignored uphill (`lane_rear_uphill:=false`, be564cb). Same line with 4WS (Run A) faulted 1.75 m before the finish. Kill switch: drop the two new arguments (= the 12-10 line). **Exactly one race stack: Ctrl+C the old launch before a new one** (12-11: two stacks ran at once, start refused). EXPOSURE/GAIN do nothing (the N60s ignore them). Battery off the IMU (it bent the heading 26 deg in 6 m). Pi battery charged.
The T3 line is the Pi's `~/start_race.sh` of 12-10 with `LANE=true SPEED=0.8` written out (copy in git:
`johnny/race/start_race_pi_2026-12-10.sh`) [33]. Speed 0.8 unless the morning 1.0 run holds the 3-11 m stretch within ~0.3 m (O3).
LiDAR safety is off in this event.
- **Exactly one race stack.** Never `--enable-drive` dashboard next to it (it holds the Nucleo port and kills base_node) [33].
- `stop_all` + `start_all` right before the race also restarts the cameras: after ~2 h the front N60 dropped to 13 fps [33].
- `--check`: both cameras at confidence 0.6 or more [7], and the IMU line must move when you turn the car by hand.
  `NO IMU` / `STUCK` (race_go then refuses to arm): power-cycle the board, battery + USB off 10 s [33].
- New since the last car run, check in the morning run: the coast model (575d3fe) and the repaired E2 encoder (9136cfd) both
  change where the turn stops [33]. The last line is GO.

## Event 3: Evader

`block_layout` = the coin flip, `ccw` or `cw`. `start_yaw` in radians, 0 = facing +x (east).

```
ros2 launch robot_bringup car.launch.py surface:=grass
ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false tracker_scan_topic:=/scan_filtered
ros2 launch robot_navigation events_car.launch.py role:=evader block_layout:=ccw controller:=simple max_speed:=1.2 evader_profile:=typical
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 150
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go
```

`typical` against every team, the strong stereo robot included [8] [9]. Max speed 1.2 [10] (O1). On the dashboard, type 1.2: its default 0 sends 1.5.
`tracker_scan_topic:=/scan_filtered` (IMU-aided grass filter, needs start_all.sh) is new on 12-11: the Evader has not run with it on grass yet (Evader re-check pending). Kill switch: drop that argument.
Same lines as a script, car on the mark, disarmed: `E3_LAYOUT=ccw bash ~/ETE-4851-Project/johnny/event3/e3_start.sh evader`, then GO `bash ~/ETE-4851-Project/johnny/event3/e3_go.sh`.

## Event 3: Hunter (O5)

**Max speed 1.2** (12-11: J44 at 1.6 was never run, and match2d 12-10_speed shows no gain for 1.6 over 1.2 against any opponent). 1.6 only if J44 passes.

```
ros2 launch robot_bringup car.launch.py surface:=grass
ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24 tracker_scan_topic:=/scan_filtered
ros2 launch robot_navigation events_car.launch.py role:=hunter block_layout:=ccw controller:=simple max_speed:=1.2
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 150
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go
```

Simple controller + 12 m tracker [8] [11]. The car must be exactly on the field centre (the 15.24 m gate uses it). It stands still for the first 60 s: correct.
Camera gate stays off [12].
Grass 12-11: this line (filtered scan) shot a parked box 3/3 within 0.42 m (test 2). Test 3 shot a cinder block: fixed in 7e22cf4 (a still track within 0.6 m of a mapped block = the block); re-run pending.
**The real blocks must match the coin flip you type**, and the car must start exactly on the centre facing +x: tracks more than ~0.6 m off a mapped block are targets.
Same lines as a script: `E3_LAYOUT=ccw bash ~/ETE-4851-Project/johnny/event3/e3_start.sh hunter`, then GO `bash ~/ETE-4851-Project/johnny/event3/e3_go.sh`.

## Event 4: Trader (O6, O8, O9, O10)

```
ros2 launch robot_bringup car.launch.py surface:=grass safety_creep_mps:=0.10
ros2 launch robot_bringup game_car.launch.py start_x:=0.0 start_y:=0.0 start_yaw:=0.0 post_localize:=true beeper_dry_run:=false
TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 150
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go --max-s 190
```

- The heat is 3:00; GO stops the car after 190 s [29].
- T1 must log `min throttle 0.21, safety True (creep 0.10 m/s)` [3]. `post_localize:=true` is required [13].
- Waiting 3.0 m off a busy post is already the code default, no argument [14]. Busy-post wait stays 25 s [15].
- `TRADER_BLOCKED_CLOSE=0.1` on T3 = the stuck-post attempt (Johnny: a robot stuck in a post: go close, beep, move on). It is a
  prefix for that one launch, so step 3 (`env | grep TRADER_` prints nothing) still holds. Dashboard: Stuck-post attempt `on` (default) [30].
- `TRADER_EXIT_BY=180` on T3 = the heat clock: before each next post, if one more trade + the exit would end after 3:00 (5 s
  margin), skip the rest and exit. Seconds since GO. Also a one-launch prefix. Dashboard: Exit by 3:00 `on` (default) [31].
- **Crossing guard: OFF on the line above, see O10.** If J47 passes, T3 starts with `TRADER_CROSS_YIELD=1 ` (in front of
  `TRADER_EXIT_BY=180`, same one-launch prefix). It holds up to 4 s for a robot predicted to cross into our side [32]. No dashboard switch.
- Add `trader_block_layout:=proposal` to T3 only if the organisers' blocks are exactly the proposal [8] [16].
- **Crab dodge (Johnny: ON for Friday [17]): in the code, but not ready, see O9.** The lines above are the
  Trader without it. With it, T1 and T3 become the two lines below. **Always both or neither.** The dashboard card has it `off` by default (621de3e).

```
ros2 launch robot_bringup car.launch.py surface:=grass safety_creep_mps:=0.10 allow_crab:=true
TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple trader_crab_dodge:=true
```

## Kill switches (Ctrl+C everything, change the line, relaunch)

| If this goes wrong | Do this |
|---|---|
| Crab dodge: bad swerve or heading drift | Drop `trader_crab_dodge:=true` from T3 and `allow_crab:=true` from T1. Without `allow_crab` the base ignores sideways commands [18]. Dashboard: Crab dodge `off` |
| Trader waits too far from a busy post | `TRADER_WAIT_CLEAR=off` in front of the T3 line [14] |
| Trader leaves a post out although there was time (or must do all four) | Drop `TRADER_EXIT_BY=180` from T3. Dashboard: Exit by 3:00 `off` [31] |
| Trader holds (CROSS_YIELD) with nobody crossing, or on every leg | Drop `TRADER_CROSS_YIELD=1` from T3 [32] |
| Trader creeps at a robot in a post and should not | Drop `TRADER_BLOCKED_CLOSE=0.1` from T3. Dashboard: Stuck-post attempt `off` [30] |
| Trader stops ~15 cm short and never beeps | Check step 3 and the T1 log line. Last resort: T1 with `safety:=false` and no creep. **No LiDAR stop: a marshal watches the back wall** [19]. Never creep 0.30 [3] |
| Trader's map pose jumps | `post_localize:=false` in T2 [19]. Last resort: 0/40 in the simulator [13] |
| Hunter chases nothing (grass clutter) | O5. Shorter reach (drop the three `tracker_` arguments) is the J36 fallback [20], but J30 says it does not fix clutter [21] |
| Race weaves, 2-3 s period | `lane_lookahead_per_mps:=1.7` [4]. Still weaving: the dashboard race card with Lane filter = false [20] |

## Open (two notes disagree, or nobody has decided)

| # | Question | What the notes say | Closes it |
|---|---|---|---|
| O1 | Evader max speed, 1.2 or 1.5 | Plan of record 1.5 [8], also the dashboard default. Car test: 1.5 failed the turn, "Friday = 1.2" [10] [21]. The card uses 1.2, the only speed that passed | J44 |
| O3 | Race speed, 0.8 or 1.0 | J32 daylight with the filter fix: 0.5 DONE 75 s (max \|y\| 0.15-0.23 m), 1.0 DONE 39.2 s, but at 1.5 m/s the front lane drops out in the 3-11 m stretch (drift up to 0.75 m). Planner: 0.8 unless the morning 1.0 run holds that stretch within ~0.3 m [33] | Morning run |
| O11 | `use_confirmed_tape` | The camera never reported the black turn tape on 12-10 (f_tape None all day), so the card keeps `false` (odometry turn) [33] | Morning run |
| O12 | Course length 28.08 or 28.96 | 28.96 = tape measure 12-02 [6]. 28.08 + finish extension 0.50 = what the Pi ran on 12-10 while tuning the turn/finish [33]. The card uses the newer 28.08 | Johnny |
| O5 | Hunter `tracker_clutter_filter:=true`? | "Safe to enable" [9]. "Only if J36 (c) and J30 both pass" [23]; neither is logged. Without it the Hunter failed on grass [21]. To enable: add it to T2 | J36 (c), J30 |
| O6 | Event 4 start pose | 0, 0, 0 is only a placeholder: "confirm the field start with Johnny" [20] | Johnny |
| O8 | Dock and crab on grass | The dock line has no logged car pass (J38, J45). Crab still needs heading change under 8 deg (J40b) and the dodge check (J42b) [17] | J45, J40b, J42b |
| O9 | Crab dodge on or off | Johnny wants it on [17]. **OFF unless it passes the gate below.** The first five faults are fixed; the re-review found two more: it steers back across a rival that stops, and on the car it may almost never start [25] | Fixes, gate, J42b, Johnny |
| O10 | Trader crossing guard `TRADER_CROSS_YIELD=1`? | Sim with the heat clock: no lost trades, +0.2 s in traffic, side hits with a crosser 46 -> 5 of 80 [32]. Recommended ON only if J47 passes; grass clutter (J30/J36: 15-20 false tracks) could cause false holds. Card default OFF | J47, planner |

**Crab dodge gate (planner, 12-10 [27]):** a paired bench on the fixed code with the car's clock, seeds 0-39 + 100-139. With the dodge and grass drift (v5d) against
off: no more routed contacts on the do-no-harm seeds, no more struck runs, no lost trades, no timeouts.

Settled (O2 and O7 closed by Johnny [29]), in case you find the old text: Hunter 1.0 or 1.2 is now 1.6. `TRADER_MIN_REQUEST=0.25` (runbook) and `0.30` (notes 12-09 19:50) are both replaced by the 0.21 grass throttle floor [3].
"Pass planner OFF" (12-10 03:45) is replaced by 04:00 [17]. "wait_clear default off" (12-09 21:05) is replaced by [14].
O4 (camera calibration) closed by J33: front h 0.237 pitch 6.30, rear h 0.235 pitch 8.40, cameras upright (ROTATE 0) [34].
The old race line (`speed_fraction:=0.5 finish_odom_extension_m:=0.10`, course 28.96) is replaced by [33].

## Sources

N = `docs/SHARED_NOTES.md` section, T = `docs/TASKS.md` row.
[1] N 12-09 Wed bring-up (J31, J34). [2] T J40b. [3] N 12-10 02:00, 87253bc, T J45. [4] N 12-08 C5 Friday parameters, d80d434.
[5] N 12-09 15:35, cee2b25. [6] N 12-02 first real-car runs. [7] T J32, `docs/NEXT_TESTS.md` J32. [8] N 12-09 22:30 plan of record.
[9] N 12-10 03:45 (on sim/event3). [10] N 12-09 evening J31/J29, a236ed4. [11] N 12-09 14:15 and 15:35. [12] N 12-09 23:55 (on sim/event3).
[13] `game_car.launch.py` header, T J38. [14] d570d9b. [15] N 12-09 20:15. [16] N 12-09 20:30 block sweep. [17] N 12-10 04:00 (on sim/event3), 3dbe418.
[18] N 12-09 20:15 crab, e213684. [19] T J38. [20] `docs/FRIDAY_RUNBOOK.md`. [21] N 12-09 19:45 J30. [22] T J33.
[23] N 12-09 22:10, 9bfdd23. [25] N 12-10 crab dodge review and 08:55 re-review (laptop T2). [26] 6f64e6d (on sim/event3), N 12-10 04:20 with its correction. [27] same N section. [28] N 12-10 06:10. [29] N 12-10 06:20.
[30] N 12-10 stuck-post close-early bench (johnny/test_logs/2026-12-10_stuck_post/summary_early.txt): 40/40 attempt + 3 trades + exit, attempt median 121 s, no new contacts.
[31] N 12-10 heat clock bench (johnny/test_logs/2026-12-10_heat_budget/summary.txt): Friday line exit by 180 s 0/80 (median 201 s, 4 trades) -> 80/80 with TRADER_EXIT_BY=180 (159 s, 3 trades), same contacts.
[32] N 12-10 16:15 crossing guard on the Friday line (johnny/test_logs/2026-12-10_cross_yield/summary_v2_exitby.txt), c69bcf0, T J47.
[33] N 12-10 18:15 car day summary (johnny/test_logs/2026-12-10_j32_lane_daylight/, 632874a, 9e565b5, f82cd84, 575d3fe, 9136cfd).
[34] N 12-10 18:15, d66598d, 86ec715, 82eb0c9.
