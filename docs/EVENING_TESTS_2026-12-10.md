# Thursday 2026-12-10 evening car tests: Event 4 (Trader), then Event 3 (Hunter, Evader)

For James, taking over from Johnny. Written by the laptop planner (Claude) at 21:20.
Competition is Friday 12-11 at 10:00. Daylight tests (race speed, turn tape, camera exposure) are Friday morning, so they are not tonight.

## 0. The rules for tonight (read first)

- **Robust play only.** Run the Friday lines exactly as written below. Do not turn on anything experimental:
  - crab dodge: OFF (failed its sim gate)
  - crossing guard (`TRADER_CROSS_YIELD`): OFF (needs J47, not tonight)
  - camera opponent detector / camera gate: OFF
  - Hunter ground-clutter filter: OFF, unless J36(c) AND J30 both pass tonight (section 5)
  - Evader flee rollout (`evader_flee_rollout`): OFF
- **Exactly one ROS stack on the car.** Before Event 4, stop the race stack (Ctrl+C its terminals). Never run the dashboard with `--enable-drive` next to a launch: it holds the motor board's serial port, and base_node dies with "Could not exclusively lock port".
- **Never `pkill -f <script name>` over ssh.** It can match and kill your own ssh session. Kill by PID (`ps aux | grep ...`, then `kill <PID>`).
- **Collisions:** hitting another robot is a DQ only if we are at fault. Braking or evading counts as not at fault. Tonight, keep a hand on Ctrl+C in the GO terminal (T5). Ctrl+C there = game reset + disarm.
- **No people in the field during a real heat** (Johnny's rule for Friday). People and boxes are OK tonight as test props, as written per test.
- **After each test, write the result in the sheet (section 11)** and save the logs (section 10). If anything fails, don't change code. Send the log to Johnny or the planner, and use the fallback written in that test.

## 1. Car state (what changed today)

- Hardware is final. Both cameras are upright (ROTATE 0) and recalibrated (J33). Wheels and nuts are back on.
- **Both encoders work** (E2 repaired by Johnny + James, J39 DONE; 9136cfd: odom_encoder both, signs [1, -1]). Odometry uses both encoders again.
- IMU: it stopped once today (all zeros, CAL 0/0/0/0). A full power-cycle fixed it (battery + USB off for 10 s). **Check that the IMU heading moves before every armed test** (section 2, step 6).
- Steering servos sometimes "snap" (the front one more). Drive battery measured 23.24 V (fine). If a servo twitches hard during a run, note the time. If it repeats, stop.
- Code: johnny/dev. Everything since this afternoon's Pi build is tests or notes only (no car code), so the Pi does NOT need a rebuild tonight. `git pull` on the Pi is fine. If it complains about local changes, don't force it: the Pi already has everything for tonight.

## 2. Before every test (2 minutes, car DISARMED)

1. Wheel nuts tight, wheels straightened by hand, nothing loose.
2. Battery: `python3 ~/ETE-4851-Project/johnny/diagnostics/ups_status.py`
3. `cd ~/ETE-4851-Project && git status -sb && git log -1 --oneline` (should say johnny/dev).
4. `env | grep TRADER_` must print **nothing**. A leftover `TRADER_MIN_REQUEST` makes every dock stop short. The TRADER_ settings below are written in front of one launch line only, never `export`ed.
5. Sensors on, dashboard OFF:

```
bash ~/ETE-4851-Project/johnny/stop_all.sh
NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh
```

6. IMU check (only if nothing else is holding the motor board port, i.e. before T1 starts): `python3 ~/ETE-4851-Project/johnny/diagnostics/imu_raw_check.py`. Turn the car by hand: H (heading) must change. If H is stuck at exactly 0.0 or CAL shows 0/0/0/0 and nothing moves: power-cycle (battery + USB off 10 s) and check again.
7. In every new terminal: `source /opt/ros/lyrical/setup.bash && source ~/ETE-4851-Project/ros2_ws/install/setup.bash`
8. Put the car on its start pose **before** T1 starts: odometry starts at zero there.
9. Start T1, T2, T3, then T4 `--check`. **Only GO after READY**, and only if the `TF map -> base_link` line shows the real start pose.
10. After the run: Ctrl+C T5/T4, then T3, T2, T1 (in that order).

---

## 3. EVENT 4: Trader (do these first)

The Friday Trader line (5 terminals):

```
T1: ros2 launch robot_bringup car.launch.py surface:=grass safety_creep_mps:=0.10
T2: ros2 launch robot_bringup game_car.launch.py start_x:=0.0 start_y:=0.0 start_yaw:=0.0 post_localize:=true beeper_dry_run:=false
T3: TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple
T4: python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 150
T5: python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go --max-s 190
```

(game_go.py lives in johnny/event3/ but serves Event 4 too.)

- **T1 must log** `min throttle 0.21, safety True (creep 0.10 m/s)`. If it doesn't, stop and check step 4.
- `TRADER_EXIT_BY=180`: the heat is 3:00. Before each next post, if one more trade plus the exit would end after 3:00 (5 s margin), it skips the rest and exits. The clock counts seconds since GO. GO stops the car after 190 s no matter what.
- `TRADER_BLOCKED_CLOSE=0.1`: Johnny's stuck-post rule. If a robot sits still in a post, the Trader goes close, beeps, and moves on.
- Waiting 3.0 m off a busy post's exit path is already the default (no setting). The busy-post wait is 25 s.
- Start pose 0,0,0 is a placeholder. Use the real start mark. If it is not at the origin facing +x, put its x/y/yaw in T2 (yaw in radians).
- Add `trader_block_layout:=proposal` to T3 only if the blocks are set up exactly as in the proposal.

### 3a. J37: post fit on the LiDAR (~5 min, DISARMED)
Car parked facing a U-post (or a cardboard U 0.81 m wide x 0.41 m deep, pocket 0.41 x 0.20 m), opening toward the car, nothing else within 1 m. Tape-measure from the car centre to the middle of the opening, e.g. 2.00 m. With start_all.sh running (no T1-T5):

```
python3 ~/ETE-4851-Project/johnny/event4/post_fit_check.py --ahead 2.00
python3 ~/ETE-4851-Project/johnny/event4/post_fit_check.py --ahead 2.00 --left 0.30
```
For the second line, move the car 0.30 m so the opening is to the car's LEFT.
**Pass:** `PASS post_fit` both times (>= 80 % good fits, median within 0.05 m / 4 deg). Save the output and `~/test_logs/postfit_<time>/scans.json`.
**Fail:** stop the Event 4 tests and send the output. Docking depends on this.

### 3b. J45: dock line exactly as Friday (~10 min, ARMED)
The Friday Trader line above, with one real U-post (or the cardboard U). Let it dock 3 times (3 GOs, or one heat).
During the dock, in a spare terminal: `ros2 topic echo /drive/status` (watch `safety_stop`).
Per dock, record: the BEEP log line, the tape gap from the nose to the post's back wall after it stops, safety_stop true/false, the time from STAGE_STOP to BEEP, and the dock speed by eye (sim assumes ~0.15 m/s).
**Pass:** BEEP with the car 0.03-0.07 m from the back wall, no contact, and it reverses out.
**Fail = it stops ~15 cm out with safety_stop true and never beeps.** Send the log. Do NOT try `safety_creep_mps:=0.30` (that rams the wall in sim). The last-resort fallback (planner's decision): T1 with `safety:=false` and no creep, and a person watches the back wall.

### 3c. Stuck-post test (~10 min, ARMED)
Put a robot-sized box (or a teammate's car) IN the pocket of one post for the whole heat. Run the Friday line, one full heat.
**Expected:** the Trader waits up to 25 s off that post's exit path. The robot doesn't move, so it creeps toward the post and beeps once it is within 0.35 m (or at the first safety stop, with a 4 s backstop). It holds through the beep, backs out, and goes on to the next post. No contact with the box.
**Note:** if the stuck post is the LAST post in its plan and time is short, the exit clock may skip it and leave. Expected, not a fault (sim: 6/20 runs, and 5 of those already had 3 trades).
Record: time of the beep at the stuck post, gap to the box at the beep, whether it moved on, trades, exit time.

### 3d. Three full Trader heats (~15 min, ARMED)
Three full heats with the Friday line, field set up as close to Friday as you can (4 posts, blocks). If possible, use 1-2 "rival" cars or boxes pushed by hand along a path, and keep people out of the path. Max 3 robots per heat on Friday.
**Pass: every heat exits before 3:00** (GO stops it at 3:10 anyway), with no contact with posts, blocks or walls.
Compare with the sim (desktop, 80 heats of the exact Friday line: 80/80 exited before 3:00, 0 contacts):

| Situation | Trades by 3:00 | Exit time (sim) |
|---|---|---|
| 1 rival moving | 3 | about 2:23 (max 2:35) |
| 2 rivals moving | 2.6 (3, sometimes 2) | about 2:46 (max 2:52) |
| 1 stuck in a post + 1 moving | 2.25 | about 2:45 (max 2:51) |

The car takes ~26 s per trade (sim 20 s), so the car may make one trade fewer or exit a bit later. Still a pass if it exits before 3:00.
Record per heat: trades, exit time, any contact, any stop longer than ~10 s (where, and what it was doing), the beep times.

### Event 4 kill switches (Ctrl+C everything, change the line, relaunch)
| If this happens | Do this |
|---|---|
| Stops ~15 cm short and never beeps | Check step 4 and the T1 log line. Last resort: T1 `safety:=false` (no creep) with a person watching the back wall |
| Waits too far from a busy post | put `TRADER_WAIT_CLEAR=off ` in front of the T3 line |
| Leaves out a post although there was time | drop `TRADER_EXIT_BY=180` from T3 |
| Creeps at a robot in a post and should not | drop `TRADER_BLOCKED_CLOSE=0.1` from T3 |
| Map pose jumps | `post_localize:=false` in T2 (last resort, sim did badly without it) |

---

## 4. EVENT 3 setup (applies to 5, 6, 7)

Field: pinwheel blocks. `block_layout` = the coin flip, `ccw` or `cw` (use `ccw` tonight unless the blocks are set up cw). `start_yaw` in radians, 0 = facing +x.
**Hunter: the car must be exactly on the field centre** (the 15.24 m field gate is centred on it). The Hunter stands still for the first 60 s (deployment minute): that is correct, not a hang.

## 5. J36(c): LiDAR ground clutter, empty field (~5 min, DISARMED)
This decides whether the Hunter's clutter filter goes on for Friday. On 12-09 without the filter, the Hunter chased 15-20 false "robots" on this grass (J30 fail: 336 goal changes, 0 shots).
Car at the field centre facing down the field, NOT armed:

```
T1: ros2 launch robot_bringup car.launch.py surface:=grass
T2: ros2 launch robot_bringup game_car.launch.py tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24 tracker_clutter_filter:=true
T3: ros2 bag record /scan /tf /tf_static /odom /perception/tracks
T4: ros2 topic echo /perception/tracks
```
60 s with **nobody** in the field. Then one person walks in from 12 m to 4 m on the centreline and stands still for 10 s.
**Pass:** at most 1 false track after the first 5 s; the person shows up by >= 8 m and stays shown while standing still.
Keep the bag (the folder ros2 bag creates; copy it into the log folder, section 10).
Then J30. If (c) **fails**, the filter stays OFF on Friday. Still run J30 (below) WITH the filter set to false and record what happens: we need that data.

## 6. J30: Hunter chases and beeps (~10 min, ARMED)
The Friday Hunter line (+ the clutter filter only if J36(c) passed):

```
T1: ros2 launch robot_bringup car.launch.py surface:=grass
T2: ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24 tracker_clutter_filter:=true
T3: ros2 launch robot_navigation events_car.launch.py role:=hunter block_layout:=ccw controller:=simple max_speed:=1.2
T4: python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 150
T5: python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go
T6: ros2 bag record /scan /tf /tf_static /odom /perception/tracks
```
(If J36(c) failed, remove ` tracker_clutter_filter:=true` from T2.)
Use **max_speed 1.2 for J30**. The 1.6 is decided by J44 next, so don't mix the two tests.
**Pass:** still for 60 s, then it spirals out (SEARCH) with nobody in view. A person moves a box (robot-sized, ~0.3 m) into view 3-5 m ahead: the car turns to it, chases, and BEEPS for each shot (max 3). Ctrl+C in T5 disarms.
**Fail** (zig-zags chasing nothing, or no beep): Ctrl+C T5, save the bag + `~/logs/event_event3.log` + `~/test_logs/goal_follower_*.csv`. With the filter on: the filter goes back off for Friday.
Record: did it spiral, seconds until it saw the box, did it chase, number of beeps, any false chasing.

## 7. J44: Hunter at 1.6 m/s, driving check (~20 min, ARMED)
Johnny: the Hunter's max speed is 1.6 m/s, the most the car can drive. **Wheel nuts checked tight first** (a nut came off on 12-09 after a fast turn).
Open grass, 10 m+ clear. Tape a start mark and goal marks.

```
T1: ros2 launch robot_bringup car.launch.py surface:=grass
T2: ros2 launch robot_bringup nav_car.launch.py controller:=simple max_speed:=1.6
T3: cd ~/ETE-4851-Project/johnny/diagnostics
```
then in T3, in order (send/save every SUMMARY line):
1. `python3 goal_test.py --forward 4` twice (straight). Re-place the car on the start mark each time.
2. `python3 goal_test.py --forward 4 --left 2` twice (the same turn as J31).
3. Only if step 2 fails: `ros2 param set /goal_follower max_lat_accel 1.2`, turn twice; then `0.9`, turn twice.
4. `python3 goal_test.py --forward 8 --left 3` once, at the best setting.

**Pass:** stop error < 0.3 m, no overshoot past the goal, peak >= 1.4 m/s on the straight, no weave.
**Result:**
- Pass at 1.6: Friday Hunter line keeps `max_speed:=1.6`. Then the Evader can also go up to 1.5 (Friday card O1; sim: Evader 10/12 wins at 1.5 vs 7/12 at 1.2). The desktop is checking this in sim right now.
- Fail at 1.6 (turn misses by > 0.3 m, or weaves): run the same steps with `max_speed:=1.5`. If that fails too: Friday Hunter = 1.2 and Evader = 1.2.
Record per run: speed setting, straight/turn, stop error, overshoot yes/no, peak speed, weave yes/no.

## 8. J29: Evader at the J44 speed (~10 min, ARMED)
~13 m of open grass.

```
T1: ros2 launch robot_bringup car.launch.py surface:=grass
T2: ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false
T3: ros2 launch robot_navigation events_car.launch.py role:=evader block_layout:=ccw controller:=simple max_speed:=1.2 evader_profile:=typical
T4: python3 ~/ETE-4851-Project/johnny/event3/game_go.py --check --wait 150
T5: python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go
```
Set `max_speed:=` to the J44 result for the Evader (1.5 if J44 passed at 1.5 or more, else 1.2).
`evader_profile:=typical` is right against every team, the strong stereo robot included.
**Pass:** READY (no FAIL lines), a scan turn, then it drives to the logged "Evader hide (...)" 11-13 m out without wandering and parks still until Ctrl+C in T5.
Record: READY time, hide point, distance parked from it, any wandering. Save `~/logs/event_event3.log`.

## 9. Optional, only if there is time left
- A second J30 run, if the first was borderline.
- One full Event 3 match with a teammate's car as the opponent (Hunter at the J44 speed). Record how long until it saw the opponent and whether it tagged.
- Do NOT run J47 (crossing guard) or J46/J41 tonight: those are experimental levers.

---

## 10. Saving the logs (important)

On the Pi, put everything from tonight in two folders inside the repo:

```
mkdir -p ~/ETE-4851-Project/johnny/event4/test_logs/2026-12-10_evening
mkdir -p ~/ETE-4851-Project/johnny/test_logs/2026-12-10_evening_event3
```
- Event 4: copy `~/logs/event_*.log`, `~/test_logs/goal_follower_*.csv`, `~/test_logs/postfit_*/`, any trader traces from tonight into the event4 folder.
- Event 3: copy `~/logs/event_event3.log`, the bag folders (J36, J30), the goal_test SUMMARY output (J44) and `~/test_logs/goal_follower_*.csv` into the event3 folder.
- Write a short `RESULTS.md` in each folder with the sheet below filled in.
- Commit on the Pi:

```
cd ~/ETE-4851-Project && git add johnny/event4/test_logs/2026-12-10_evening johnny/test_logs/2026-12-10_evening_event3 && git commit -m "Evening car tests 2026-12-10 (James)"
```
The Pi cannot push (no GitHub login there). Tell Johnny it is committed. The laptop fetches it from the Pi over ssh and pushes it.
If bags are bigger than ~50 MB, leave them on the Pi (don't commit) and write their path in RESULTS.md.

## 11. Results sheet (fill in, send to Johnny)

```
J37 post fit:      ahead 2.00 -> PASS/FAIL ___   left 0.30 -> PASS/FAIL ___
J45 dock x3:       gap to wall ___/___/___ m   beep Y/N ___   safety_stop ___   STAGE_STOP->BEEP ___ s   contact Y/N
Stuck post:        beep at ___ s, gap ___ m, moved on Y/N, trades ___, exit ___ s, contact Y/N
Heat 1:            rivals ___  trades ___  exit ___ s  contacts ___  long stops ___
Heat 2:            rivals ___  trades ___  exit ___ s  contacts ___  long stops ___
Heat 3:            rivals ___  trades ___  exit ___ s  contacts ___  long stops ___
J36(c) filter on:  false tracks after 5 s ___   person seen at ___ m   standing still kept Y/N  -> PASS/FAIL
J30 Hunter:        filter on/off ___  spiral Y/N  saw box at ___ s  chase Y/N  beeps ___  false chasing Y/N
J44 at 1.6:        straight err ___/___ peak ___   turn err ___/___ overshoot Y/N weave Y/N   8x3 turn err ___
  (1.5 if needed): ...
J29 Evader:        speed ___  READY ___ s  hide point ___  parked ___ m from it  wandering Y/N
IMU / servo notes: ...
```

## What the planner decides from this (so you know why each test matters)
- J37 + J45 + stuck post + 3 heats: the Friday Trader line is confirmed, or changed with a kill switch from section 3.
- J36(c) + J30: clutter filter on or off for Friday (O5 on FRIDAY_CARD).
- J44: Hunter 1.6 or 1.2; Evader 1.5 or 1.2 (O1).
- J29: the Evader line is confirmed at that speed.

## 12. ADDED 21:45: one-post dock drill ("post occupied" on the grass)
We only have ONE physical post. The Trader's map always has 4 posts in the corners (robot_navigation/config/event_posts.json). post_1: centre (7.76, 7.76), opening (7.91, 7.91), staging (8.47, 8.47), opening facing AWAY from the field centre (outward +45 deg).
On the car, "post occupied ..." comes from `lane_busy`. It counts any LiDAR track that is NOT flagged known_post (only within 0.75 m of the map's post centre) or a grey block, and lies within 0.9 m of the docking lane (opening to staging + 0.5 m), or is moving toward it. Things that trigger it on the grass:
1. The physical post is not where the map puts post_1 (relative to the start pose). The post itself then becomes a "robot" in its own lane.
2. People standing near the post or the lane (watchers!). Stay > 2 m from the lane, behind the car.
3. Spare cinder blocks or bags near the post. They are not in the block map, so they count as robots: move them > 2 m from the lane.
4. Grass clutter tracks (J36: 15-20 false tracks; the filter is off).

**Drill setup (matches the map exactly):** put the post's opening facing the car, with the car's nose 3.0 m from the opening on the pocket's centreline (car pointing straight into the pocket). Start the line with this pose in T2:
`start_x:=10.0 start_y:=10.0 start_yaw:=-2.356`
(map: car at (10, 10) facing the field centre; post_1 opening 2.97 m dead ahead, staging 2.15 m ahead.) After the first trade it heads for post_2 (19 m away): Ctrl+C T5 there.
If it still says occupied: `ros2 topic echo /perception/tracks` while it waits. Look for tracks with known_post false near x,y = 7.9, 7.9 and send them.
