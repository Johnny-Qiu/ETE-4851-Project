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
