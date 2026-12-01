# Outdoor test recordings, 2026-11-30 / 12-01

Recorded on the Pi by `johnny/diagnostics/test_log.py` at 25 Hz (one row per FW9 telemetry line), gzip-compressed.
Columns: `t` (s from start of the file), dashboard `state`, held `keys`, `duty1/duty2` (%, after motor signs),
`steering` (-1..1, +1 = D), `cmd_front/cmd_rear` (us), `travel`, raw encoder counts `E1/E2` (16-bit, wrap),
`rate1/rate2` (counts/s), IMU `H/R/P` (deg; H = FW9 NDOF compass-fused heading, clockwise +), `CAL`, `VALID`, `ERR`,
servo readback `S1/S2` (us, 0 = disarmed), `ARM`, `D1/D2`, `CMDERR`. Setup: motor1 -1, motor2 +1, front +1, rear -1,
travel 400 (forward = negative counts). Results and interpretation: docs/SHARED_NOTES.md (2026-11-30, 12-01).

| File | Test | Where in the file |
|---|---|---|
| j1_circles.csv.gz, j1_circles_2.csv.gz | J1 full-lock circles, ~35 % throttle, pavement then wet grass | whole files |
| j2_distance.csv.gz | J2 3 straight runs at 25 %, pavement; tape 4.616 / 4.394 / 4.877 m | t 1708-1722, 1857-1870, 1944-1959 |
| j5_speed.csv.gz | J5/J7 pavement 25/50/75/100 % + 50 % reverse, then wet grass 50/100 % and reverse 50/100 % (D tap at 914.6 s); later straights at 100 % with small steering (front servo shifting) | t 661-755 pavement, 884-930 grass, 935-1240 later runs |
| j3_north.csv.gz | J3 nose N/E/S/W, still >= 19 s each | N 566-605, E 609-635, S 640-660, W 664-710 |
| j4_imu_b.csv.gz | J4 still 6 min (on charger), then wheels in the air 50 % 19 s and 100 % 36 s | still first, motors at the end |
