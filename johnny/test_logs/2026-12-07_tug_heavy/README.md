# 2026-12-07 — Tug of war, Swerve HEAVY configuration

**Result (Johnny):** the car in the heavy configuration ("swerve heavy") weighs **20.4 lb** and was able to pull
**515 lb**: 5 cinder blocks, a teammate and an iHerb green automation robot. The run that pulled 515 lb was not noted; the last full-power run, `tug_20261207_200740.csv`
(25.8 s at 100 %, heading error never more than 3.2 deg), is the likely one.

Program: `johnny/tug_of_war/high_school_demo.py` (commits 0ab3c87 / 628f862): 100 % duty, 0.3 s ramp, runs until
Ctrl+C, heading hold on (kp 0.8, ki 0.3, max 8 deg). Physical front (LiDAR end) steers, physical rear (rope end)
locked (`--steer-mode rear`, board servo S1). Servo centres 1500 / 1500 us (no trim saved).

Session notes:
- Until ~19:50 the rear drive motor and the rear servo signal were unplugged / the servo signal cables were swapped
  (found by Johnny). Runs before about 19:56 are setup and debugging, not pull results.
- `tug_20261207_193441.csv`: 10 % check with the wheels up, car turned by hand.
- IMU magnetometer was never calibrated (CAL x/3/3/0 or 0/3/0/0 all session), so the heading can drift or jump.
- Copied from the Pi's `~/test_logs/`.

| Log | Pull (s) | Max heading error (deg) |
|---|---|---|
| tug_20261207_195622 | 4.2 | 23.5 |
| tug_20261207_195647 | 11.0 | 26.7 |
| tug_20261207_200223 | 4.0 | 2.8 |
| tug_20261207_200317 | 9.0 | 2.8 |
| tug_20261207_200740 | 25.8 | 3.2 |
