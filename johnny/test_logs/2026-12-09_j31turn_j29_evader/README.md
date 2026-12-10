# 2026-12-09 evening: J31 1.2 m/s turn, J29 Event 3 Evader (car on grass, wheel nut refitted)

## J31 turn at 1.2 m/s (`goal_test.py --forward 4 --left 2`, nav_car max_speed:=1.2) - PASS
`SUMMARY max_speed 1.20 m/s goal (4.13,1.72) EKF stop (4.05,1.89) error 0.19 m (-0.09 past, +0.17 left), heading error
-6 deg, time 5.9 s, closest 0.21 m, weave 0.48 m (p-p 0.69), peak EKF speed 1.26 m/s, past goal -0.01 m.` 0 safety-limit rows.
The path is one S (right 0.2 m, then a 0.48 m bulge left, then onto the goal), no back-and-forth; the 0.2 m weave limit is
for the straight runs (0.8 m/s bulges 0.20 m on the same goal, 1.5 m/s ends 0.37 m off = FAIL).
**J31 result: Friday max speed 1.2 m/s.** File: `goal_test_20261209_191201.csv`.

## J29 Event 3 Evader from the dashboard - PASS (with the two fixes below)
Settings: evader, blocks ccw (no physical blocks placed), Evader vs typical, faces 0, simple, max speed 1.2.
Driven through the dashboard HTTP API by `ev3_client.py` on the Pi (Start, holds the 3 s lease, GO/Stop from a file).

- READY after 3 s, no FAIL lines. Hide plan: `Evader hide (-12.97, 0.85) m [random, seed 977486703]` (behind the start).
- GO 19:31:07: SCAN 9 s, DEPLOY: swung round left (~1.5 m off the start->hide line during the U-turn), straight at
  ~0.8-0.9 m/s (peak 0.92), overshot ~0.6 m and hooked back, DEPLOY_SETTLE, HIDE at 32.8 s at (-13.17, 0.90):
  0.21 m from the hide point. Still (v 0, throttle 0) for 25 s until Stop. 0 safety stops, 0 IMU jumps.
- **Phantom "Hunter":** `game.hunter_seen` was set the whole run, always ~2.5-2.8 m straight AHEAD of the car
  (start: (0.97,-2.34); at the hide: (-10.5, 0.1) with the car at (-13.17,0.90) yaw -14 deg = 2.8 m dead ahead),
  same as base_node clear_ahead 2.4-2.6 m everywhere. It moved 13 m with the car, so it is the LiDAR seeing the grass
  ahead (scan plane ~3-4 deg nose-down at 16 cm, or tall grass), not an object. Same as the J36 near clutter.
  Check the LiDAR is level before J30 / Friday: a phantom Hunter 2.8 m ahead can make the Evader flee and the
  Hunter chase nothing.
- Files: `game_go_20261209_193107.jsonl` (run log, 10 Hz), `event_event3.txt` (= ~/logs/event_event3.log: the
  first Start 19:26 that failed with "package not found", then the good run).

## Bugs found and fixed
1. **Dashboard Event 3 never started on the car** (`event_runner.py`): `ROS_SETUP && launch1 & launch2 & launch3`
   sourced the workspace only inside the first background job (&& binds tighter than &), so game_car,
   events_car and the READY check said "Package 'robot_bringup'/'robot_navigation' not found". ROS_SETUP is now its
   own statement (`... || exit 1; `). Test runs the real bash line with stub ros2/python3.
2. **Stop did not disarm through game_go** (`game_go.py`, same in `race_go.py`, `goal_test.py`): rclpy's SIGINT
   handler shuts the context down before `finally`, so `game reset` raised "context is invalid" and the disarm call
   never ran (the car disarmed only because base_node was stopped too). Now
   `rclpy.init(signal_handler_options=SignalHandlerOptions.NO)`, and a failed reset no longer skips the disarm.
   Proven on the Pi with a real SIGINT (default: cleanup FAILED; NO: cleanup ok).
