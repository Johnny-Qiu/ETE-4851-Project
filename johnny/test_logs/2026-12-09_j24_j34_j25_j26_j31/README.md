# 2026-12-09 J24 / J34 / J25 / J26 / J31 on grass (James at the car, Claude Code on the laptop over SSH)

Details + conclusions: docs/SHARED_NOTES.md 2026-12-09 entry. Car: FW11 (E2 on PC6/PC7), E1-only odometry
(`drive_setup.json` odom_encoder e1, car-only odom_encoder_sign +1), base `car.launch.py surface:=grass`, `nav_car.launch.py` (simple).

| CSV | Test | max_speed | SUMMARY (goal_test.py) | Measured |
|---|---|---|---|---|
| goal_test_20261209_103705.csv | J25 try 1 (E2 broken, both-encoder odometry) | 0.8 | ABORTED no progress: odometry 0 while the car drove (E2 A/B shorted -> slip rule) | invalid |
| goal_test_20261209_113650.csv | J25 3 m | 0.8 | SUCCEEDED error 0.15 m (-0.04 past, +0.15 left), weave 0.18, peak 0.90 | 9 ft 11 in |
| goal_test_20261209_113913.csv | J25 4 m + 2 m left | 0.8 | SUCCEEDED error 0.14 m (-0.13 past, +0.05 left), heading +9 deg, peak 0.86 | 14 ft 9 in start->stop |
| goal_test_20261209_114233.csv | J26 backpack ~1.5 m | 0.8 | ABORTED (safety 0.00 m/s from 2.7 s), clear_ahead 0.03-0.04 m | 1-3 cm gap, no contact |
| goal_test_20261209_114656.csv | J31 3 m | 1.2 | SUCCEEDED error 0.08, weave 0.04, peak 1.32 | |
| goal_test_20261209_114805.csv | J31 3 m | 1.2 | SUCCEEDED error 0.10, weave 0.07, peak 1.29 | 9 ft 11 in |
| goal_test_20261209_114941.csv | J31 3 m | 1.5 | SUCCEEDED error 0.13, weave 0.08, peak 1.65 | |
| goal_test_20261209_115027.csv | J31 3 m | 1.5 | SUCCEEDED error 0.16, weave 0.13, peak 1.63 | |
| goal_test_20261209_115112.csv | J31 4 m + 2 m left | 1.5 | SUCCEEDED but error 0.37 m (+0.37 left), weave 0.40 (p-p 0.78) = FAIL (> 0.3) | |
| goal_test_20261209_115248.csv | J31 4 m + 2 m left | 1.2 | INVALID: wheel nut came off (heading +53 deg in 0.3 s, aborted at an obstacle) | disregard |

Encoder captures (raw Nucleo telemetry, base_node stopped; `enc_diag.py <out.txt>` logs E1/E2/P2/A2/B2/X2/G2/C2 on change):
- enc_swap.txt: FW10, front/rear pairs swapped at the header: E1 counts, E2 all invalid.
- enc_fw11.txt: FW11, pairs mixed across inputs: PC6/PC7 toggle independently, X2 0 (pins OK).
- enc_rewired.txt: FW11, one motor per input: E1 1483 counts clean, E2 1013/1013 invalid.
- enc_newjumpers.txt: new jumper wires on PC6/PC7: still all invalid -> motor encoder/cable fault (J39).

J34 frames: bringup_20261209_101814 (front = open lot, rear = moisture blur), bringup_20261209_102501 (front = backpack ahead).
