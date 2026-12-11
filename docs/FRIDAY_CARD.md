# Friday launch card (Fri 2026-12-11, 10:00; code freeze 07:00)

Typed commands for the Pi, branch `johnny/dev`. Details and logs: `docs/FRIDAY_RUNBOOK.md`. Where the two differ, this card has
the newer value. `[n]` = source, listed at the end. **`(O1)` etc. = not settled, see Open before using that line.**

## Step 0, Thursday 10:00, once, BEFORE any `git pull` on the Pi

Wednesday night's crab settings (steering trims, crab angles) and logs exist **only on the Pi** [28]. Commit and push them first. Do not stash, reset or overwrite them.

## Before every match (2 minutes, DISARMED)

1. Wheel nuts tight [1], wheels straightened by hand [2], battery: `python3 ~/ETE-4851-Project/johnny/diagnostics/ups_status.py`.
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

## Event 2: speed race (daylight only [4]) (O3, O4)

```
bash ~/ETE-4851-Project/johnny/stop_all.sh
NO_DASHBOARD=1 NO_LIDAR=1 bash ~/ETE-4851-Project/johnny/start_all.sh
ros2 launch robot_bringup race_car.launch.py course_length_m:=28.96 speed_fraction:=0.5 lane_filter:=true finish_odom_extension_m:=0.10 filter_rear_lane_jumps:=true lane_lookahead_per_mps:=1.4
python3 ~/ETE-4851-Project/johnny/race/race_go.py --check
python3 ~/ETE-4851-Project/johnny/race/race_go.py
```

Values [4] [5], length measured [6]. LiDAR safety is off in this event. `--check`: both cameras at confidence 0.6 or more [7]. The last line is GO.

## Event 3: Evader

`block_layout` = the coin flip, `ccw` or `cw`. `start_yaw` in radians, 0 = facing +x (east).

```
ros2 launch robot_bringup car.launch.py surface:=grass
ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false
ros2 launch robot_navigation events_car.launch.py role:=evader block_layout:=ccw controller:=simple max_speed:=1.2 evader_profile:=typical
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 150
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go
```

`typical` against every team, the strong stereo robot included [8] [9]. Max speed 1.2 [10] (O1). On the dashboard, type 1.2: its default 0 sends 1.5.

## Event 3: Hunter (O5)

Max speed 1.6 [29]. **If J44 fails at 1.6 (turn misses by more than 0.3 m, or it weaves): type 1.2**, also on the dashboard.

```
ros2 launch robot_bringup car.launch.py surface:=grass
ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24
ros2 launch robot_navigation events_car.launch.py role:=hunter block_layout:=ccw controller:=simple max_speed:=1.6
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 150
python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go
```

Simple controller + 12 m tracker [8] [11]. The car must be exactly on the field centre (the 15.24 m gate uses it). It stands still for the first 60 s: correct.
Camera gate stays off [12].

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
| O3 | Race speed, 0.5 or 1.0 | Dashboard default 0.5 [5]. J32 plans 50 % twice, then 100 % twice [7]. No lane-filter run in daylight is logged | J32 |
| O4 | Camera calibration for the lane filter | Both cameras are refit and clear again [28], but mounted higher, so the old calibration no longer fits [22]; `camera_geometry.json` is unchanged since 12-02 | J33, then J32 |
| O5 | Hunter `tracker_clutter_filter:=true`? | "Safe to enable" [9]. "Only if J36 (c) and J30 both pass" [23]; neither is logged. Without it the Hunter failed on grass [21]. To enable: add it to T2 | J36 (c), J30 |
| O6 | Event 4 start pose | 0, 0, 0 is only a placeholder: "confirm the field start with Johnny" [20] | Johnny |
| O8 | Dock and crab on grass | The dock line has no logged car pass (J38, J45). Crab still needs heading change under 8 deg (J40b) and the dodge check (J42b) [17] | J45, J40b, J42b |
| O9 | Crab dodge on or off | Johnny wants it on [17]. **OFF unless it passes the gate below.** The first five faults are fixed; the re-review found two more: it steers back across a rival that stops, and on the car it may almost never start [25] | Fixes, gate, J42b, Johnny |
| O10 | Trader crossing guard `TRADER_CROSS_YIELD=1`? | Sim with the heat clock: no lost trades, +0.2 s in traffic, side hits with a crosser 46 -> 5 of 80 [32]. Recommended ON only if J47 passes; grass clutter (J30/J36: 15-20 false tracks) could cause false holds. Card default OFF | J47, planner |

**Crab dodge gate (planner, 12-10 [27]):** a paired bench on the fixed code with the car's clock, seeds 0-39 + 100-139. With the dodge and grass drift (v5d) against
off: no more routed contacts on the do-no-harm seeds, no more struck runs, no lost trades, no timeouts.

Settled (O2 and O7 closed by Johnny [29]), in case you find the old text: Hunter 1.0 or 1.2 is now 1.6. `TRADER_MIN_REQUEST=0.25` (runbook) and `0.30` (notes 12-09 19:50) are both replaced by the 0.21 grass throttle floor [3].
"Pass planner OFF" (12-10 03:45) is replaced by 04:00 [17]. "wait_clear default off" (12-09 21:05) is replaced by [14].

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
