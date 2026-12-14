# Autonomous Ground Vehicle: competition day 2026-12-11 and project record

**Result: 2nd place overall** (Fall 2026 AV Competition, ETE 4851; five teams; Events 1-4 + design evaluation).
Team car "swerve": Raspberry Pi 5 + STM32 Nucleo motor board, 4-wheel-steer (both axles steer), RPLIDAR C1,
two NexiGo N60 cameras, BNO055 IMU, wheel encoders. Code: this repo, branch `johnny/dev`; the robot was taken apart
after the event, so this file and the logs below are the record of how it ran.

Repo history: 1,112 commits (303 of them on 12-10 and 12-11). Day-by-day reasoning, test results and decisions:
`docs/SHARED_NOTES.md` (entries 2026-12-11 02:00-14:10). Every run of the day: `johnny/test_logs/2026-12-11_competition_day/RUNS.md`.

## 1. The final setup per event (what ran in competition)

| Event | Run files (on the Pi) | Key settings | Code |
|---|---|---|---|
| 1 Tug of war | `python3 johnny/tug_of_war/tug.py` (Enter = pull) | 100 % duty, 0.3 s ramp, front-axle heading hold (PI, +-8 deg), auto re-arm | `johnny/tug_of_war/tug.py` |
| 2 Speed race | T1 `bash johnny/race/race_start.sh`, T2 `bash johnny/race/race_run.sh` | course 27.9 m, speed 0.8, lane filter, front axle uphill / rear axle on the return (`race_steer_mode:=single`), rear camera ignored uphill, finish extension 0.5 m | be564cb, fc59e5f |
| 3 Hunter | `e3_start.sh hunter` + `e3_go.sh` (y/n) | GO = the 1:00 release (search starts 3 s after y), 12 m LiDAR tracker on the IMU-aided grass filter, simple controller 1.2 m/s, still tracks within 0.6 m of a mapped block ignored, shot ladder 0.40/0.30/0.20 m | e6e51c5, 7e22cf4 |
| 3 Evader | `e3_start.sh evader` + `e3_go.sh` (y/n) | profile `johnny`: random open hide 12.5-13 m at once, still the full minute, then run for the diagonal zone the moment the Hunter is sensed (or at 2:00), stop only 2 m inside it | aa51c50, 385d3be |
| 4 Trader | `e4_start.sh X Y HDG` + `e4_go.sh` (y/n) | start at the origin facing +y; beep + count a post within 1.0 m of its opening and move on; LiDAR safety stop on; leave the field before 3:00; camera off | 599151a, 2b1128d, 6dd7bd4 |

Event 3 field (both roles): 4 single cinder blocks in a pinwheel, 6.10 m out, 0.61 m off each centre line, coin flip
`E3_LAYOUT=ccw|cw`. Event 4: 4 U posts at (+-7.76, +-7.76) opening to the corners, no other obstacles.

## 2. Best runs on record

- **Race 08:54 (35.4 s, "the most perfect run")**: `johnny/test_logs/2026-12-11_race_final/race_20261211_085403.csv`.
- **Hunter 05:21**: parked box, 3/3 shots at 0.42 / 0.33 / 0.31 m. **Hunter 06:57**: chased a person walking the field, 2 shots.
- **Evader 13:35 / 13:43**: hid, held the stationary minute, fled at the Hunter release and reached the diagonal zone
  (crossed at the corner, which led to the 2 m extraction margin).
- **Trader 10:55**: blind dock from 2 m, beep at 10.5 s, post counted, clean undock.

## 3. What went wrong on the day and how it was fixed (good interview material)

| Problem seen on the car | Root cause (found from the logs) | Fix |
|---|---|---|
| Race drifted left off the lane | A battery zip-tied on the IMU bent its compass heading under motor current (26 deg in 6 m while the camera saw the car straight) | Battery moved off the IMU |
| Race lost the lane at 1.0 speed; sun-facing rear camera pulled the estimate | Front camera blank at speed; rear camera into the sun | Speed 0.8, rear camera ignored uphill, single-axle steering (be564cb) |
| Race overshot the top tape by 30 in | Odometry from encoder E1 alone reads ~2.5 % short (E2 counted half: bad encoder) | Course length 27.9 m |
| Hunter fired at a cinder block | Block tracks sat 0.3-0.8 m from their map spots (placement + LiDAR sees only the near face) | Still tracks within 0.6 m of a mapped block are the block (7e22cf4) |
| Hunter chased "robots" on empty grass | The rigid LiDAR tilts into the ground over bumps | IMU-aided ground-ring filter (/scan_filtered); a shim could not help |
| Buzzer silent | Wire off GPIO26 / pin 37 | Re-wired; buzzer test before every match |
| Pi died three times | UPS battery sags to cut-off under load well before 0 % (died at 21 %) | Battery check in every run file (>= 30 %), 36 W charger |
| Trader drove off the field | GO re-run on an old stack: the map still had the car by post 2 | GO guard: one GO per start, pose within 0.5 m / 20 deg (2160417) |
| Trader hit a post arm | Map heading jumped 36 deg mid-dock and the blind dock steered on it; Pi overloaded by the camera | Blind dock dead straight on wheel speed (c8172f5), camera off |
| Trader never READY at the origin | `0 0 90` became start_x 0 (integer) and crashed the game adapter: no map frame | Start pose always passed as decimals (6dd7bd4) |
| Evader fled 1 s after parking | A person beside it counted as the Hunter before 1:00 | Nothing is the Hunter before the 1:00 release (f8e7bbb) |
| Nav2 stuck at startup (no costmap) | Lifecycle change_state timed out | Start files bring map/planner up themselves (f1be762) |

## 4. Not finished / what to build on

- Encoder E2 (bad encoder or cable): odometry ran on one axle only.
- AprilTag/ArUco post detection works (`johnny/event4/post_tag_node.py`) but never produced a dock fit on the car; the
  competition tag family/size was never published by the organisers.
- A real two-wheels-in dock + beep (the rules' trade) only happened once (blind dock, 10:55); the final Trader beeped
  near posts instead.
- LiDAR on a suspension or a tilt-compensated mount would remove the grass "robots" at the source.
- Camera exposure: the N60s ignore v4l2 exposure while streaming (sweeps showed identical brightness).

## 5. Where everything is

- Run index: `johnny/test_logs/2026-12-11_competition_day/RUNS.md` (rebuild: `python johnny/diagnostics/day_runs_index.py . 2026-12-11`).
- Logs copied from the Pi: `johnny/test_logs/2026-12-11_competition_day/pi/` (fetch: `bash johnny/diagnostics/fetch_day_logs.sh 2026-12-11`).
- LiDAR recordings (large, not in git): laptop `data/2026-12-11_grass_bags/` and `data/2026-12-11_competition_bags/`.
- Earlier test logs: `johnny/test_logs/2026-12-*`, `johnny/event4/test_logs/2026-12-*`; best-run settings: `docs/BEST_RUNS.md`;
  launch card: `docs/FRIDAY_CARD.md`; strategy: `docs/STRATEGY.md`; rules proposal: `docs/RULES_CHANGES.md`.
- Videos: Johnny's own (match them to RUNS.md by the start times).

## 6. Competition-time runs (11:50-14:40), heat by heat

Times = Pi clock at GO (match them to the videos). Start pose in field metres/degrees (+x east, +y north, centre = origin).
"Code" = the johnny/dev commit the Pi was running (built from the commits pushed just before). Game log =
`johnny/test_logs/2026-12-11_competition_day/pi/game_runs/game_go_20261211_<HHMMSS>.jsonl`; race logs in `pi/race/`.
Bags (LiDAR + TF + odometry + tracks, mcap) = private archive `data/2026-12-11_competition_archive/bags/<name>/`.

| GO | Event / role | Start pose | Code | Result (from the log) | What went wrong / notes | Bag |
|---|---|---|---|---|---|---|
| 12:10:11 | 2 race | start line, lane centre | fc59e5f run files (course 27.9, 0.8, single axle) | **DONE 43.0 s** | Slower than the 35.4 s morning run; front camera had dropped off USB at 11:59 and was re-plugged | none (no LiDAR in Event 2) |
| 12:33:53 | 3 Evader | (0, 0), 0 deg, blocks ccw | c8172f5 (profile typical) | extracted 48 s | Fled 1 s after parking (31 s): a person beside it counted as the Hunter before 1:00 -> f8e7bbb | e3_evader_1229 |
| 13:27:51 | 3 Hunter | (0, 0), 0 deg, ccw | f1be762 (GO = 0:00, holds 63 s) | 1 shot, then evader_extracted at 64 s | Ended itself: its target was already in the Evader's safe zone at release | e3_hunter_1327 |
| 13:35:42 | 3 Evader | (0, 0), 0 deg, ccw | aa51c50 (profile johnny) | hid in zone III 22 s, still to 60 s, fled at release, extracted 76 s | Stopped 7-13 cm past the corner by odometry: short of the zone for the referee -> 385d3be (2 m margin) | e3_evader_1334 |
| 13:43:46 | 3 Evader | (0, 0), 0 deg, ccw | aa51c50 | hid zone III, fled at 60 s, extracted 84 s | Same shallow finish (4 cm) | e3_evader_1342 |
| 13:57:54 | 3 Hunter | (0, 0), 0 deg, ccw | e6e51c5 (GO = 1:00 release) | **3 shots** (3.6 s, 9.4 s, 46.1 s), DONE 46.7 s | y sent through the FIFO set-up; searched from 3 s as asked | e3_hunter_final_1351 |
| 14:32:58 | 4 Trader | (9.32, 9.32), -135 deg (practice post) | 2ae23bd, camera on | no post fit -> blind dock at post_2 aborted, 107 s, 0 trades | Map/post fit trouble; led to the near-beep request | e4_dock2m_1431 |
| 14:38:42 | 4 Trader | (9.32, 9.32), -135 deg | 599151a, near beep 1.5 m | **beeped post_1 (1.2 s), post_2 (21.9 s), post_4 (43.5 s), EXIT at 134.7 s** | 3 of 4 posts by near beep; then near beep set to 1.0 m (2b1128d) | e4_dock2m_1437 |

Later the same afternoon (14:41-15:05) the Trader was started from the origin (`e4_start.sh 0 0 90`) several times
(bags e4_trader_14xx/15xx) but never reached GO: `0` was passed as an integer and crashed the game adapter (fixed
6dd7bd4). Every run of the day, practice included: `johnny/test_logs/2026-12-11_competition_day/RUNS.md`.

## 7. How to replay a heat

**A. The recorded data (exact, what the car saw).** The bag has `/scan`, `/scan_filtered`, `/tf`, `/odometry/filtered`,
`/perception/tracks` (+ `/cmd_vel`, `/beep` in Event 3):
```
ros2 bag play data/2026-12-11_competition_archive/bags/e3_hunter_final_1351
ros2 bag info data/2026-12-11_competition_archive/bags/e3_hunter_final_1351      # topics, duration
```
View in RViz/Foxglove, or re-run perception on it (e.g. `ros2 run robot_perception tracker_node --ros-args -r scan:=/scan_filtered`)
to test a tracker or filter change against the real grass. The game log (`game_go_*.jsonl`, 10 Hz) has the car's map
pose, the strategy state and every beep: plot it next to the video.

**B. The strategy in simulation (same code, simulated car + opponent).**
- Event 3 Evader, as run in competition (profile johnny, ccw):
  `python simulation/match2d/match2d.py --seed 0` with the Evader built from `EVADER_PROFILES['johnny']`
  (see `simulation/match2d/README.md`; `scorecard.py --compare` for A/B over many seeds).
- Event 3 Hunter: same simulator, Hunter side (`hunter_bench.py`); GO = 1:00 release = the Hunter's clock starting at 60 s.
- Event 4 Trader from the competition start, with the competition switches (the simulator reads the same env vars):
  `TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 TRADER_BLIND_DOCK=1 TRADER_NEAR_BEEP_M=1.0 python simulation/trader2d/trader2d.py --start 0,0,1.5708 --blocks none -v`
  (`--start 9.32,9.32,-2.3562` for the 14:38 practice-post start).

**C. The full ROS stack in CoppeliaSim** (`simulation/coppeliasim/`, `docs/SHARED_NOTES.md` sim entries) for a
3D re-run with Nav2; the competition launch lines are in section 1 and in each run folder's `e4_lines.txt`.

## 8. What the logs say about each heat (analysis, 2026-12-13)

Per-heat timelines (every decision + reason, safety stops, stalls, pose jumps, wall clock for the videos):
`johnny/test_logs/2026-12-11_competition_day/timelines/` (README = one-paragraph summary per heat). Field figures:
`.../figures/<heat>.png`. Heats are marked **HEAT** in `RUNS.md` (`heats.json`).

| Heat | Finding | Root cause / lesson |
|---|---|---|
| Hunter 13:27 | Shot once at release, then **ended its own game at 64 s ("evader_extracted")** | The track it locked at the origin already counted as "in the Evader's safe zone": the extraction test is ambiguous on the centre lines. Fix idea: require the target to be >= 0.5 m into the safe zone and to have been tracked moving, before giving up. |
| Hunter 13:57 | **Started believing it faced -42 deg** (0 at the 13:51 setup); shots at 3.6, 9.4 and 46 s | The car was most likely turned between the stack start and GO: everything (block map, field edges) rotated 42 deg. The GO guard only checks the pose at GO-script start; re-check at "y". |
| Evader 13:35 / 13:43 | Held the stationary minute, fled at 1:00, extracted 4-13 cm past the corner | The "Hunter within 2 m" at the release was a track that had followed the car out and back (a person with it, see the figure). The shallow finish led to the 2 m extraction margin (385d3be). |
| Trader 14:38 | Near beeps at 3 posts, then **held by the LiDAR safety stop 70 s** near post 3 until the 3:00 exit | Something 2-9 cm in front (a person, the post arm or the rope) and map heading corrections of 37-52 deg per step from post localization; the near beep itself counts 0 trades under the written rules (wheels never inside). |
| Race 12:10 | DONE 43.0 s (best of the day 35.4 s at 08:54) | Front camera had dropped off USB at 11:59 (re-plugged); secure camera cables. |

## 9. Where the bags ended up (2026-12-13)

- **All 45 bags, compressed (zstd, 975 MB, 17x smaller; SHA-256 list `SHA256SUMS`):** laptop
  `data/2026-12-11_competition_archive/bags_zst/` (verified) and the Pi `~/test_logs_zst/` (in the teammate's SD image).
  USB stick: not yet. The first stick failed a capacity test (fake size); waiting for a SanDisk stick, see docs/COMPETITION_ARCHIVE_TODO.md.
- 11 bags (the 14:31-15:05 Trader runs, the morning Hunter tests) were never closed by the recorder: re-indexed on the
  Pi before compressing (`ros2 bag reindex`), so all 45 play.
- No camera topics were recorded in any bag (LiDAR, TF, odometry, tracks, cmd_vel, beep only).
- Presentation video of the grass filter (from bag j30, 12-10 23:20): `johnny/test_logs/2026-12-11_competition_day/media/`.
