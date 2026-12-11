# Next in-person tests (written 2026-12-01 overnight by Claude Code)

Order matters: each step makes the next one safe. Results go in `docs/SHARED_NOTES.md` (Claude can write them up
if you paste the output). Pi address over Tailscale: see the start command in your notes.

## 2026-12-11 04:40 Friday: Event 3 grass tests, dark (laptop planner; Event 4 paused, Event 2 at daylight)

Why this order: J29 Evader passed 12-09 (only needs a re-check after tonight's E1 odometry + IMU-only heading).
**The Hunter has never shot on grass** (J30 12-09: 336 goal changes on ground clutter, 0 shots; 12-10 run no shot), so
it is the most important. Shots need a gap < 0.40 / 0.30 / 0.20 m to the target with the car closing (hunter.py).
Stack each time: `bash johnny/start_all.sh` (starts LiDAR + /scan_filtered), then T1-T3 below. One stack only.

| # | Test | Time | Pass | Decides |
|---|---|---|---|---|
| E3-0 | DISARMED: Hunter stack up, tracker on `/scan_filtered`, empty field 60 s, `ros2 topic echo /perception/tracks`; dashboard LiDAR view: front-left sector has returns (03:00 blind +120..+180 deg) | 5 min | <= 1 false track after 5 s; a person walking in straight ahead is tracked by >= 4.5 m (blind past ~4.7 m until the LiDAR shim; 7-10 m to the sides) | tracker input for J30 |
| E3-1 | J30a Hunter vs a PARKED box (Friday Evaders park): box ~4 m ahead, 1 m off the centreline, placed before GO | 5 min | after 60 s it drives to the box, beeps 1-3 times, no wall contact | Hunter line works at all |
| E3-2 | J30b Hunter vs a MOVED box: nothing in view, after 60 s it spirals; a person slides the box into view 3-5 m ahead | 5 min | turns to it, chases, beeps; no zig-zag on nothing | search + chase |
| E3-3 | J29 Evader re-check, Friday line (max_speed 1.2) | 8 min | READY, scan turn, drives 11-13 m to "Evader hide", parks still | Evader line confirmed |
| E3-4 | J44 Hunter 1.6 straight x2 + turn x2 (goal_test.py), only with 10 m clear grass you can SEE; else first light | 15 min | stop err < 0.3 m, no overshoot, no weave | Hunter 1.6 vs 1.2 |

Hunter line for E3-0..E3-2 (= Friday card Hunter line + filtered scan; max_speed 1.2 until J44 passes):
T1 `ros2 launch robot_bringup car.launch.py surface:=grass`
T2 `ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24 tracker_scan_topic:=/scan_filtered`
T3 `ros2 launch robot_navigation events_car.launch.py role:=hunter block_layout:=ccw controller:=simple max_speed:=1.2`
T4 `ros2 bag record /scan /scan_filtered /tf /tf_static /odometry/filtered /perception/tracks /cmd_vel`
then `game_go.py --check --wait 150`, `game_go.py --go`. Car on the field centre. If E3-0 is worse on /scan_filtered
than on /scan, drop the `tracker_scan_topic` arg. Fallbacks if J30 still never shoots: send the bag +
~/logs/event_event3.log + goal_follower csv to Claude right away (code freeze 07:00).
Logs: johnny/test_logs/2026-12-11_event3_<test>/.

## 2026-12-10 Thursday: order of the day (Johnny on campus 10:00 - sundown ~16:45; laptop planner 05:10)

Rules: nobody walks in the field during a run except to place a stand-in robot/box; every test as Friday (grass,
Friday launch lines in docs/FRIDAY_RUNBOOK.md); push each test's logs to johnny/test_logs/2026-12-10_<test>/ right
after it (no more logs stuck on the Pi). Wednesday's James runs may be weak, so the Event 4 tests below re-measure
what they measured (floor speed, dock gaps, crab heading). Times are car time.

| # | When | Test (TASKS row) | Why it matters Friday |
|---|---|---|---|
| 0 | 10:00, 15 min | Wheel nuts, `git pull` johnny/dev, colcon build (all Friday packages), start_all.sh | Everything below |
| 1 | 10:15, 20 min | Rear camera: tilt it further down FIRST, then J33 refit of both lenses (measured lens heights) | Race lanes + rear robot distance |
| 2 | 10:35, 20 min | J41 detector in daylight, front + REAR: a ~1 x 1 ft robot/box at 0.3, 0.6, 1, 2 m behind and in front; log fps on the Pi, box distance vs tape, false alarms with an empty field | Decides the rear-camera back-out guard and camera use at all |
| 3 | 10:55, 25 min | J37 post fit (if not done), then J45/J38 Friday dock line with crab dodge ON, 3 docks | Dock beep gap 0.03-0.07 m at the 0.21 floor; re-measures J35 |
| 4 | 11:20, 25 min | J43 wait_clear (box docked in the first post) + stuck-post rule (box left in a post all heat: we do the other posts, then drive within 0.35 m, beep, move on) | Event 4 traffic rules |
| 5 | 11:45, 35 min | J40b crab heading hold (J40c only if a run is >= 8 deg), then J42b crab dodge with a pushed box / teammate's car as the rival (slow same-way + oncoming + a still one that must NOT be dodged) | Crab dodge is ON Friday |
| - | 12:20 | Lunch / battery | |
| 6 | 13:00, 45 min | Full Event 4 heats x3 exactly as Friday (4 posts, a teammate car or pushed box as traffic), time vs 3:00 | The real score |
| 7 | 13:45, 25 min | Rear-camera back-out guard, only if it has landed (TASKS) and step 2 passed | Safe back-out instead of blind |
| 8 | 14:10, 25 min | J44 1.5 m/s (nuts checked) | Friday max speed 1.2 -> 1.5? |
| 9 | 14:35, 60 min | Event 2 race: J32 lane-filter daylight runs (4 runs) | Event 2 |
| 10 | 15:35, 45 min | Event 3: J36 (c) clutter + J30 Hunter re-run, then 2 Evader matches (J29 line) | Event 3 |
| 11 | 16:20 | Push every log; send the planner the SUMMARY lines | Friday decisions overnight |

If short on time drop from the bottom of Event 3 first; never skip 3, 5, 6.

## J42b: Trader crab dodge on grass (~15 min, Johnny + a walker; desktop Claude 2026-12-10)

What: the Friday Trader line with the crab dodge ON. The car should sidestep in crab (heading kept) past (1) a person
walking slowly ahead the same way and (2) a person walking toward it, then rebuild onto its path. Open grass, no posts
nearer than 4 m to the test line, start well clear of the field corners. Kill switch: drop `allow_crab:=true` /
`trader_crab_dodge:=true` (or dashboard card Crab dodge `off`).

Set-up: a routed leg needs the Trader running, so use the dashboard card "4. Trader" (Crab dodge `on`, default) or the
runbook section 4 hand lines. The first post must be at least 8 m away along open grass, and the walker starts **after
20 s** (the dodge never starts earlier). The tracker must see the walker: game_car's 8 m tracker range is fine. Record:
`ros2 topic echo /goal_follower/status > ~/logs/j42b_status.txt` and `ros2 bag record /cmd_vel /perception/tracks /odometry/filtered`.

1. **Overtake (3 runs):** after GO, at about 20-25 s the walker walks at ~0.3-0.4 m/s along the car's line, 3-4 m in front of it.
   Pass = the car crabs out (status `dodge` OUT -> ABREAST -> RETURN, `crab_vy` != 0), keeps >= 0.4 m from the walker, its heading
   changes < 8 deg (J40b rule), it returns to its line and the Trader carries on. Fail = it stops behind the walker for more
   than 3 s (dodge did not start: note the status line), turns instead of crabbing, or weaves.
2. **Oncoming (3 runs):** the walker walks toward the car on its line at ~0.8 m/s from ~6 m. Pass = crab out early (time to
   contact < 4 s), >= 0.4 m clearance, back on line after. Walker: step aside if the car keeps coming at < 1.5 m (the base
   reflex should stop it; note it if it does).
3. **Do-no-harm (1 run):** a walker standing still on the line: the car must NOT dodge (a stationary robot is neither
   case). It stops on the reflex and the follower routes as today.

Report to Claude: per run pass/fail, the closest distance, the heading change, and the j42b_status.txt + bag.
If 1 or 2 fails in a way that is not the walker's, Friday runs Crab dodge `off`.

## 2026-12-09 Wednesday: order of the day (planner, written 2026-12-08 22:00; ~4 h of car time)

Each step needs the one before it. Rows are in docs/TASKS.md "Waiting on Johnny"; paste the SUMMARY lines to Claude.
Daylight is ~07:00-16:45: J32 (cameras) must be done before dark, so start it by 14:30 at the latest.

| # | Step | Time | Why first / what it unlocks |
|---|---|---|---|
| 1 | **J24** `git pull` + colcon build on the Pi (no driving) | 10 min | Pulls the base_node crash fix (213fd84). Without it, any run can die seconds after an IMU heading jump |
| 2 | Install the new LiDAR + cameras (same models), then **J34** `sensor_bringup.py` (laptop is writing it tonight) | 15 min | PASS on scan rate, mount direction, both cameras; saves frames for the calibration check |
| 3 | **J33** camera calibration check (Codex C9). Recalibrate only if it says the markers are > 5 cm off | 10-30 min | Lane detection for J32 |
| 4 | **J25 + J26** simple follower 3 m straight, then box in the way | 20 min | Confirms the follower and LiDAR safety on the new LiDAR |
| 5 | **J31** same at `max_speed:=1.2` x2, then `1.5` x2; also one `--forward 4 --left 2` at 1.5 (a turn) | 15 min | Friday Evader speed. SUMMARY will print weave + peak speed (worker 55 tonight). **Sim: 1.0 m/s = 0/12 Evader wins, 1.2 = 7/12, 1.5 = 10/12** vs a 1.0 m/s Hunter: use the highest passing speed as the dashboard Max speed in J29 |
| 5b | **J36** tracker at 12 m on grass (DISARMED: walk a box in from 12 m, people outside the field, 1 min empty) | 15 min | The dashboard Hunter now uses a 12 m tracker by default (sim 12/12 vs 10/12). If J36 fails, set "Hunter LiDAR tracker reach" = 8 before J30 |
| 6 | **J29** Evader, then **J30** Hunter from the dashboard, ~13 m open grass | 40 min | The Friday Event 3 stack end to end |
| 7 | **J32** Event 2 lane-filter runs (section below), DAYLIGHT | 1 h | Friday Event 2 mode |

**Report after each event run (Pi, no ROS needed; paste the J.. PASS/FAIL block to Claude).** GO = `game_go.py --go`
now writes `~/logs/game_go_<date_time>.jsonl` (needs the 75d6fba pull):
- J29: `python3 johnny/diagnostics/event_run_report.py --test J29 --out ~/logs/report_j29.txt`
- J30: `python3 johnny/diagnostics/event_run_report.py --test J30 --out ~/logs/report_j30.txt`
- J38: run the Event 4 stack by hand, everything logged into one file (`L=~/logs/event_trader.log`):
  T1 `ros2 launch robot_bringup car.launch.py surface:=grass safety_creep_mps:=0.10 2>&1 | tee $L`,
  T2 `ros2 launch robot_bringup game_car.launch.py post_localize:=true beeper_dry_run:=false 2>&1 | tee -a $L`
  (**post_localize:=true is required for Event 4**: odometry only = 0/40 in trader2d, laptop T1),
  T3 `ros2 launch robot_navigation events_car.launch.py role:=trader 2>&1 | tee -a $L`,
  then `python3 johnny/event3/game_go.py --check --wait 150 | tee -a $L` until READY, and at the start
  `python3 johnny/event3/game_go.py --go | tee -a $L`; afterwards
  `python3 johnny/diagnostics/event_run_report.py --test J38 --event-log ~/logs/event_trader.log --out ~/logs/report_j38.txt`

Skip J28 (MPPI): Friday is `controller:=simple` for both roles. If a step fails, send the log and move to the next
step that does not depend on it (for example, J32 only needs steps 1-3).

## 2026-12-09 morning — Wed sensor bring-up (J34), replacement LiDAR + cameras (~15 min, car DISARMED, any floor)

Same models as before (RPLIDAR C1, NexiGo N60). The script only listens; it never arms or drives.
`johnny/diagnostics/sensor_bringup.py`; every check prints PASS/FAIL and a SUMMARY line. Run it after J24 (code onto
the Pi), before J25 and before any Event 2/3/4 test.

### A. Devices (2 min, BEFORE start_all.sh)
1. Plug in the LiDAR and both cameras. `python3 ~/ETE-4851-Project/johnny/diagnostics/sensor_bringup.py --devices-only`
2. **Expect FAIL on all three the first time:** the start scripts open the devices by their `/dev/.../by-id` names,
   which contain each unit's serial number. A new unit of the same model has a different name. The FAIL line prints
   the new path:
   - LiDAR: put it in `Updated Files/start_lidar.sh` (`serial_port:=...`).
   - Cameras: `FRONT=` / `REAR=` in `johnny/cameras/start_cameras_wide.sh`. To tell front from rear: unplug the
     rear camera, run `--devices-only` again; the one left is FRONT.
3. Run `--devices-only` again: PASS x3. Push the two path changes (Claude can do it from the pasted output).

### B. Stack up (3 min)
`bash ~/ETE-4851-Project/johnny/start_all.sh` (normal; car stays disarmed). Then
`python3 ~/ETE-4851-Project/johnny/diagnostics/sensor_bringup.py`. Expect PASS for lidar (>= 9 Hz, frame `laser`,
> 80 % valid), tf (base_link -> laser = lidar_mount.json), camera front/rear (>= 15 Hz, brightness 20-235), base.
It saves one frame per camera to `~/test_logs/bringup_<time>/front.png`, `rear.png` (for C9: is the old J19
calibration still good?).

### C. LiDAR mount (5 min): two box placements
1. Box (or a backpack) straight in front of the car. Tape from the LiDAR's spin axis (centre of the LiDAR) to the box
   face, e.g. 0.50 m: `python3 .../sensor_bringup.py --front-m 0.50`. PASS = within 5 cm, near 0 deg.
2. Box on the car's LEFT side, ~0.5 m from the LiDAR, nothing else within 1 m:
   `python3 .../sensor_bringup.py --left`. PASS = about +90 deg. "mirrored" = the LiDAR is mounted the other way up
   from `upside_down` in `johnny/config/lidar_mount.json`; "rotated" = run `johnny/diagnostics/lidar_front_check.py`
   (box in front) and send the angle (sets `yaw_rad`).

### D. What to send Claude (and push)
The terminal output of A, B and C, plus `~/test_logs/bringup_<time>/` (the two frames). Event 4 post fit needs C1
(new LiDAR on the same mount: the U-post fit uses the scan geometry).

## New cameras: recalibrate (J33)

After the J24 build, use the same N60 models and upright 640 x 360 images that the lane node receives. Keep the car parked on a level floor throughout the check. Allow 10-30 minutes for both cameras.

1. Before J34 saves its frames, mark the floor directly under each lens. Run a straight line outward from each mark parallel to the car's centreline, forward for the front lens and backward for the rear. Make small tape crosses centred on that line at 1.00 m and 2.00 m. Measure to the centre of each cross from the lens plumb point. Keep the camera mounts level side-to-side. If the saved J34 frame lacks either cross, take another upright image with both visible.
2. In an image viewer with a pixel-coordinate readout, record the centre of each cross in the **original** 640 x 360 frame. The origin is the top left, U increases rightward and V increases downward. Record U and V for the near cross first, then the far cross. A second independently annotated frame can check repeatability. Keep the images and all four readings per frame. For a focal-length refit, also measure the height of the lens above the floor and place a third cross at a measured lateral offset (for example, 1.00 m out and 0.30 m to the right in that camera's direction of travel). Record its U and V.
3. On the Pi, source the J24 workspace. Run the check once per camera, substituting the actual path and pixel coordinates. The rear camera uses the same near/far order.

    ```bash
    cd ~/ETE-4851-Project
    source /opt/ros/lyrical/setup.bash
    source ros2_ws/install/setup.bash
    python3 -m robot_perception.calibrate_lane_camera --config-dir johnny/config \
      --camera front --frame "$front_image" "$near_u" "$near_v" "$far_u" "$far_v"
    ```

4. For a second capture, append another `--frame IMAGE U_1M V_1M U_2M V_2M` group to the same command. The first frame fits the mount and the second checks it if the old calibration fails. Read both projected marker positions and their errors. If both are within 0.05 m, retain the current calibration. If either exceeds 0.05 m, verify the tape placement and pixel readings. For an acceptable refit, repeat the command with `--install`: it replaces `johnny/config/camera_geometry.json` and keeps the old file next to it as `camera_geometry.json.<date-time>.bak` (gitignored; send it with the frames). The default fit retains the existing focal lengths and estimates lens height, pitch and yaw. To fit the focal lengths as well, supply the measured height and lateral mark, e.g. `--lens-height-m "$height_m" --offset-marker 1.00 0.30 "$offset_u" "$offset_v"` for the example layout. Supply one offset marker per frame, in frame order. Use the same arguments on the preview and install commands. Repeat the read-only check with a fresh frame and independently read pixels. Both marks on each camera must pass before J32.
5. Restart the lane node so it reads the saved calibration. Send the front and rear images, pixel readings, before/after output, and any changed configuration with the J33 result. The daylight J32 run checks lane performance while moving.

## 2026-12-09 daylight — J32 Event 2 lane-filter runs (Johnny + James; ~1 h on the race course)

Goal: confirm the lane-filter race mode (`lane_filter:=true`) for Friday: 50 % x2, then 100 % x2, in DAYLIGHT only
(at night the cameras are blind while moving). Background: SHARED_NOTES "2026-12-08 — Claude C5 worker: Event 2 lane
filter in CoppeliaSim (results + Friday parameters)". The sim checked the steering loop at the real ~0.5 s delay;
it could NOT check the cameras, so today is the camera test. Need: the car, both repaired cameras mounted, one person
on Ctrl+C (disarm) for every run, one person walking beside the car watching the lane lines.

### A. Code onto the Pi (5 min)
The Pi stays on `johnny/dev`. Before you start, Claude merges sim/event3 into johnny/dev: check that it did.

    cd ~/ETE-4851-Project && git status            # must be clean apart from logs
    git checkout johnny/dev && git pull
    grep -c lane_lookahead_per_mps ros2_ws/src/robot_navigation/robot_navigation/race_node.py   # >= 1
    grep -c filter_rear_lane_jumps ros2_ws/src/robot_bringup/launch/race_car.launch.py           # >= 2
    grep -c lane_width ros2_ws/src/robot_navigation/robot_navigation/lane_filter.py              # >= 1
    cd ros2_ws && source /opt/ros/lyrical/setup.bash
    colcon build --packages-select robot_description robot_navigation robot_perception robot_bringup
    source install/setup.bash
If a grep prints 0, stop: the merge is not on johnny/dev yet (tell Claude).

### B. Camera check after the repair (2 min, car parked centred at the start line)

    ls /dev/v4l/by-id/ | grep N60      # two cameras: one name contains Apr_21_2023 (FRONT), one Sep_8_2023 (REAR)
If a name changed (a camera was swapped), stop and send Claude the new names: the camera scripts look for these.

    NO_DASHBOARD=1 NO_LIDAR=1 bash ~/ETE-4851-Project/johnny/start_all.sh        # T1: cameras only
    ros2 topic hz /camera_wide/front/image_raw      # T2: ~10 s, then Ctrl+C. Pass: 25-30 Hz
    ros2 topic hz /camera_wide/rear/image_raw       # Pass: 25-30 Hz
    python3 ~/ETE-4851-Project/johnny/race/capture_lane_frames.py --tag j32_cam_check
Open one saved PNG of each camera (`ls ~/ETE-4851-Project/johnny/race/frames/*/j32_cam_check*`): upright, front
looks up the lane, rear looks down it, both lane lines sharp, no fog or water spots on the lens. Fail any of these:
stop and send Claude the frames (the repair changed something).

### C. Race launch + parameter check (3 min)
`cat ~/start_race.sh`: its `race_car.launch.py` line must contain `lane_filter:=true` (from LANE=true),
`finish_odom_extension_m:=0.10`, `filter_rear_lane_jumps:=true` and `lane_lookahead_per_mps:=1.4`. Add the ones that
are missing to that line. Until this commit the launch file silently DROPPED `finish_odom_extension_m` and
`filter_rear_lane_jumps`, so the race ran with 0.0 / false whatever the script said.

    LANE=true bash ~/start_race.sh                   # T3, speed 50 % (speed_fraction:=0.5)
    ros2 param get /race_runner lane_filter                 # True
    ros2 param get /race_runner lane_lookahead_per_mps      # 1.4
    ros2 param get /race_runner finish_odom_extension_m     # 0.1
    ros2 param get /race_runner filter_rear_lane_jumps      # True
    ros2 param get /race_runner speed_fraction              # 0.5
Any other value: fix the start_race.sh line and relaunch before driving.

### D. Static lane check (3 min, never arms)

    python3 ~/ETE-4851-Project/johnny/race/race_go.py --check
- Centred at the start: both cameras confidence >= 0.6, front offset and rear offset within +-0.10 m, width ~1.52 m.
- Slide the car 0.3 m LEFT (facing uphill): front offset ~ +0.3, rear offset ~ -0.3 (the rear camera faces
  backwards, so its sign is flipped; the filter flips it back). Same sign on both = a camera was remounted the wrong
  way: stop and tell Claude.
- Push the car by hand ~5 m up the lane: confidence stays >= 0.5 most of the time.

### E. Runs (each one: car centred on the start line, pointing up the lane; `race_go.py`, Ctrl+C = disarm)

    python3 ~/ETE-4851-Project/johnny/race/race_go.py
| Run | Speed | Expect | Pass |
|---|---|---|---|
| 1, 2 | 50 % (as launched in C) | ~72-74 s | `DONE`, no wheel touches a lane line, no growing side-to-side swing |
| 3, 4 | 100 %: Ctrl+C T3, relaunch with speed_fraction 1.0 (edit start_race.sh or pass it), re-check `ros2 param get /race_runner speed_fraction` | ~37-40 s | same |

Abort (Ctrl+C) if a wheel crosses a line or the swing grows from one wobble to the next. Watch for:
- **Weave**: the car swings left-right with a 2-3 s period (the night runs did, +-9 to +-40 deg). If it weaves at 50 %:
  relaunch with `lane_lookahead_per_mps:=1.7`, re-check the parameter, repeat run 1. Do not go to 100 % while it
  weaves at 50 %.
- **Slow drift to one side** without swinging: note which side and where on the ramp (steering pull or a camera bias).
- **Finish**: the car must stop past the finish tape; note the gap from the finish line to the rear wheel edge.
Do not run 100 % if both 50 % runs did not pass.

### F. What to send Claude (and push)
- For each run, the summary JSON that race_go.py prints (`result`, `finish_s`, `max_lane_offset_m`), plus what the
  watcher saw: line touches, weave, drift side, finish gap.
- Logs: `mkdir -p ~/ETE-4851-Project/johnny/test_logs/2026-12-09_event2_lane_filter && cp ~/test_logs/race_2026120[9]_* $_`
  (the csv has yaw, lane_y, lane_accepted / lane_rejected per row), and the camera-check frames in johnny/race/frames.
  Then `git add johnny/test_logs/2026-12-09_event2_lane_filter johnny/race/frames && git commit -m "J32 lane-filter daylight runs" && git push`
  (on johnny/dev; stage those two folders only).

## 2026-12-08 14:00 — J9 + first Event 3 on the car (Claude desktop; ~1.5 h, grass, open space)

Goal: decide **simple vs MPPI** today, then run the Evader and the Hunter on the car once each. Same tests as TASKS
rows J24 (A), J25-J26 (B), J27-J28 (C), J29-J30 (D): one row each with its pass criteria. Done in sections 1-11
above already: J8, J10, J11, J18. James has Event 2 (daylight, `LANE=true bash ~/start_race.sh`).
Need: the car, a tape measure, tape for a start mark, a cardboard box (~robot size), one person ready on STOP.
Everything below already ran in ROS on the desktop with a fake car; nothing has moved the real car yet.

### A. Code onto the Pi (5 min)
Merged into `johnny/dev` (3282806), so the Pi stays on its usual branch:

    cd ~/ETE-4851-Project && git status            # must be clean apart from logs
    git checkout johnny/dev && git pull
    cd ros2_ws && source /opt/ros/lyrical/setup.bash
    colcon build --packages-select robot_description robot_navigation robot_hardware robot_perception robot_bringup
    source install/setup.bash
    python3 -c "import robot_navigation.goal_follower; print('ok')"


### B. J9 with the simple follower (20 min)
Car on a taped start mark, nose along an open 6 m line. Three SSH terminals, all `source`d as above.

    T1: bash ~/ETE-4851-Project/johnny/stop_all.sh; NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh
        ros2 launch robot_bringup car.launch.py surface:=grass          # LiDAR safety ON (default)
    T2: ros2 launch robot_bringup nav_car.launch.py                    # wait for "Managed nodes are active" (~10 s)
    T3: cd ~/ETE-4851-Project/johnny/diagnostics
        python3 goal_test.py --forward 3                 # tape a goal mark 3 m ahead first
        python3 goal_test.py --forward 4 --left 2        # lateral goal
        python3 goal_test.py --forward 3                 # with the box ON the line at ~1.5 m: must STOP (LiDAR
                                                         # safety), then ABORT after 10 s. It does NOT steer round
                                                         # unknown objects (only the posts/blocks it is told about)
Each prints `SUMMARY ... error X m`; also tape-measure the real stop vs the goal mark. Pass: stops within ~0.4 m,
no weaving (>2 side-to-side swings = fail, tell Claude), never touches the box. Default max speed 0.8 m/s; faster:
`nav_car.launch.py max_speed:=1.2`.

### C. MPPI on the Pi: speed test first (car DISARMED, 5 min), then the same goals (15 min)
What decides MPPI is not CPU %: it must finish every control cycle in 40 ms (25 Hz). Each cycle simulates 1500
candidate paths x 60 steps (mppi_tuned.json) on ONE core; the Pi 5's other 3 cores run cameras, LiDAR, EKF, tracker.
A late cycle = late steering = weaving. Run this with the cameras on too (start_all.sh starts them), like a match.

    T2: Ctrl+C, then  ros2 launch robot_bringup nav_car.launch.py controller:=mppi 2>&1 | tee ~/test_logs/mppi_launch.log
        note the seconds until "Managed nodes are active" (desktop ~20 s)
    T3: python3 goal_test.py --forward 10 --no-arm --timeout 20     # car NOT armed: MPPI computes, wheels stay still
    T4 (same time): ros2 topic hz /cmd_vel           # read the average rate while T3 runs
    T5 (same time): top -d 1 -H                      # controller_server threads; also the total idle %
    afterwards:     grep -c "missed its desired rate" ~/test_logs/mppi_launch.log

Read it as: **/cmd_vel >= 24 Hz and no "missed" lines -> MPPI keeps up.** Then use the Pi fully: repeat T2-T4 with
`nav_car.launch.py controller:=mppi mppi_profile:=heavy` (2500 samples instead of 1500). If the tuned profile FAILS,
repeat with `mppi_profile:=light` (800 x 45). Keep the heaviest profile that still holds 24+ Hz with no misses, and
drive the three goal_test.py runs from B with it. Nothing passes -> simple for Friday. Also pick MPPI only if it activates in < 60 s and, when driving,
does not stall or shunt back and forth, and stops at least as close as simple.

### D. Event 3 from the dashboard (30 min, needs ~13 m of open grass around the start)
Stop T1-T3 (Ctrl+C), `bash ~/ETE-4851-Project/johnny/stop_all.sh`, then normal `start_all.sh`, open the page.
Event card -> **3. Evader / Hunter**. The car must be ON its start mark before Start (the EKF starts at zero there);
"Car faces" = its heading in the field frame (just use 0 today = whatever way it points is +x).

1. **Evader**: Role evader, Blocks ccw, Evader vs typical, Controller = the winner of C. Start. Wait for
   `READY after N s` in the log (if NOT READY: the FAIL lines say what is missing). GO. It turns to scan, drives
   to an open hide 11-13 m out, parks for its minute. Stop after it parks (or if it heads for anything). The log's
   "Evader hide (...)" line says where it meant to go: tape-measure roughly.
2. **Hunter**: Role hunter, **Controller simple** (whatever C says: sim simple 12/12 vs MPPI 5/12). Start, READY, GO. It sits still for 60 s (deployment minute: that is correct), then
   spirals out. Have someone carry/push the box as the "Evader" into its view ~3-5 m ahead: it should chase, and
   BEEP for each shot (3 max). Stop.
3. Write down for each: READY time, anything that surprised you.

### What to send Claude afterwards
The SUMMARY lines from B and C, the MPPI activation time and CPU, and these files (commit + push them into
`johnny/test_logs/2026-12-08_j9_event3/`): `~/test_logs/goal_test_*.csv`, `~/test_logs/goal_follower_*.csv`,
`~/logs/event_event3.log`.

## 0. FIRST: Event 1 tug of war is Friday (J18, ~20 min, 50:1 motors fitted)

    bash ~/ETE-4851-Project/johnny/stop_all.sh
    python3 ~/ETE-4851-Project/johnny/tug_of_war/tug.py --check          # never arms
    python3 ~/ETE-4851-Project/johnny/tug_of_war/tug.py --duration 5     # WHEELS IN THE AIR first

1. Wheels in the air: do they spin in the pulling direction? (else `--reverse`). Twist the car by hand while it
   runs: the wheels should steer against the twist.
2. On grass with a luggage scale on the hitch, 5 s each: `--duty 100`, `--duty 75`, `--duty 50`; ballast in the
   two candidate spots (STRATEGY.md 0A). Note the scale peaks; keep the best.
3. One pull while someone drags the scale sideways: the nose should stay on line. Send Claude the
   `~/test_logs/tug_*.csv` file names.

## 1. Hardware fixes (no software)

- **J17 rear camera**: only the front NexiGo shows up on USB. Reseat the rear camera's cable, then on the Pi:
  `ls /dev/v4l/by-id/` must list two different N60 serials.
- **J12 front servo ground**: power OFF (XT60 unplugged). Wire Nucleo GND -> FRONT servo black wire, like the rear.
- **J15**: wheels in the air, mark a tire, turn it exactly 10 turns by hand while the dashboard shows E1; note the
  count change (~24,000 or ~19,600, see `johnny/config/drivetrain.json`).

## 2. Dashboard drive (as before): J12 check + heading hold

1. Start normally (`start_all.sh` from the laptop SSH command), open the dashboard.
2. 100 % straight on pavement, steering centred: does the front still shift right? (J12 result)
3. Tick **Heading hold** on the page (under the power slider). Hold W only, no A/D: the label shows
   `holding NNN deg`. The car should now stay straight instead of drifting 7-31 deg per 5 m. Try 50 % and 100 %.
   If it wobbles side to side, untick it and tell Claude (gains are provisional until J6).

## 3. J16 + J8: first ROS drive, WHEELS IN THE AIR (about 10 min)

On the Pi (one SSH terminal):

    bash ~/ETE-4851-Project/johnny/stop_all.sh
    NO_DASHBOARD=1 bash ~/ETE-4851-Project/johnny/start_all.sh
    cd ~/ETE-4851-Project && git pull && cd ros2_ws && source /opt/ros/lyrical/setup.bash
    colcon build --packages-select robot_hardware robot_bringup robot_perception && source install/setup.bash
    ros2 launch robot_bringup car.launch.py safety:=false

Second SSH terminal:

    source /opt/ros/lyrical/setup.bash && source ~/ETE-4851-Project/ros2_ws/install/setup.bash
    python3 ~/ETE-4851-Project/johnny/diagnostics/ros_drive_check.py

It asks you to confirm the wheels are off the ground, arms, spins the wheels forward at 0.3 m/s, then turns left,
then stops sending commands and measures the watchdog. Answer its questions; paste the `RESULTS` line to Claude.
`safety:=false` is ONLY for this wheels-up test (the LiDAR would otherwise see the table and refuse to move).

## 4. J6 steering speed (phone slow-mo, 5 min, can be indoors)

Wheels in the air, dashboard armed, Snap mode, lock slider at max. Film the front wheels from above at 240 fps with
the keyboard in frame. Tap and hold D, release, tap and hold A, release; 3 times. Count frames from key press to the
wheel stopping (240 fps: 1 frame = 4.2 ms). Paste the counts to Claude.

## 5. Later, after 3 and 4 pass (outdoors, Claude assists live)

- **J10 EKF square** (needs ~3 x 3 m clear, pavement then grass). Car on a taped start mark, nose along the first
  side. Terminal 1: `ros2 launch robot_bringup car.launch.py` (safety on). Terminal 2:
  `python3 ~/ETE-4851-Project/johnny/diagnostics/ekf_square.py --name pavement_1`. Terminal 3:
  `python3 ~/ETE-4851-Project/johnny/diagnostics/square_drive.py` -> the car arms, drives a 2 m square with 0.6 m
  rounded corners at 0.4 m/s using only the EKF, stops where the EKF thinks the start is, disarms. Ctrl+C in
  terminal 2. Tape-measure from the start mark to the car (= EKF error) and send it with the printed numbers.
  Pass: < 3 % of the ~11.8 m path (~0.35 m) on pavement, < 5 % (~0.6 m) on grass.
- **J9 first Nav2 goals**: 3 m straight, then with a box in the way (needs Codex's Nav2 launch for the real car).
- **J14 footage** for the rope / black-line detector: record both cameras over the lines, posts and a robot-sized box.
