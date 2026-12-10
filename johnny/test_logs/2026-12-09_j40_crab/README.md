# 2026-12-09 J40: crab (same-phase) steering on the car - PARTIAL (mechanics pass, open-loop heading fails)

`car.launch.py surface:=grass allow_crab:=true`, `johnny/diagnostics/crab_test.py` (15 deg crab, lead 1.5 s, crab 2 s,
tail 1 s). Johnny measured with a tape measure by eye; heading from the EKF (IMU verified, see below).

## (1) Wheels in the air - PASS
`RESULT {"crab_deg_left": 15.0, "pulses_left": ["1879", "1879"], "crab_deg_right": -15.0, "pulses_right": ["1121", "1121"]}`
Johnny: all four wheels pointed LEFT, then RIGHT. (A normal 4WS turn gives mirrored pulses, e.g. 1146 / 1854.)

## (2) Driving on grass
| Run | Speed / side | Sideways: Johnny / wheel odom / expected | Forward (Johnny / wheels) | Heading change (EKF) |
|---|---|---|---|---|
| 1 | 0.6 left | ~6 in / 0.23 m / 0.32 m | ~6 ft / 1.92 m | 133 deg (Johnny first said straight) |
| 2 | 0.6 right | "a little" / 0.28 m / 0.32 m | ~7 ft / 2.27 m | +19 deg (IMU rose all run) |
| 3 | 1.0 left | **19 in (0.48 m)** / 0.53 m / 0.54 m (89 %) | 13 ft 9 in / 4.34 m | **+3.5 deg** |
| 4 | 1.0 right | ended 14 in LEFT (car turned) / 0.53 m right / 0.54 m | 14 ft 4 in / 4.37 m | **+44 deg** (Johnny: it did turn) |

Files: `run1_0.6_left.txt` .. `run4_1.0_right.txt` (RESULT lines). Bags of IMU / EKF / wheel odom / drive status for
run 2, the open-loop straight, the 3 m goal and run 3 stay on the Pi (~/test_logs/j40/bag_*, 80 MB).

**Verdict:** crab mechanics PASS (same-phase wheels, sideways displacement matches the command: run 3 89 %, wheel
odometry 0.53 vs 0.54 m), but **open-loop crab does not hold the heading** (3.5 to 44 deg, always to the left).
The Event 4 passing planner must close the loop on heading during crab (wz from the EKF yaw error), not crab open-loop.
Johnny's idea for run 4: wheels not straight at the start; while disarmed the servos get no pulses ("0000", limp),
so they can be knocked off centre between runs (they re-centre on arm).

## IMU check (prompted by the big EKF headings)
- Open-loop straight 0.6 m/s, 3 s (`straight_open_loop.py`, `j40_straight_..200247.csv`): IMU +8 deg left in 1.5 m;
  Johnny saw "straight" (8 deg is hard to see; SHARED_NOTES already has open-loop left drift 7-31 deg per 2.5-5 m).
- J25 repeat, goal_test --forward 3 at 0.8 (`goal_test_20261209_200826.csv`): SUCCEEDED, error 0.14 m, heading
  error -9 deg; Johnny: stopped ~9 ft ahead, nose slightly right = matches the EKF. **IMU / EKF heading is fine.**
