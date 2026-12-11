# Event 2 race, 2026-12-11 morning: the FINAL line (Johnny: "the most perfect run")

Run files: `johnny/race/race_start.sh` (terminal 1) + `johnny/race/race_run.sh` (terminal 2). Card: docs/FRIDAY_CARD.md Event 2.

| Run | Log | Line | Result |
|---|---|---|---|
| B 08:47 | race_20261211_084713 | course 28.08, single axle, rear camera off uphill | DONE 45.4 s; overshot the top tape by 30 in (Johnny) |
| C 08:51 | race_20261211_085059 | course 27.6 | stopped short of the top tape (stopped by hand) |
| **FINAL 08:54** | **race_20261211_085403** | **course 27.9** | **DONE: turn 18.0 s (front lane seen 94 %), finish 35.3 s; Johnny: perfect** |

Final line: `course_length_m:=27.9 speed_fraction:=0.8 lane_filter:=true heading_fallback:=true tile_seams:=true
target_overshoot_m:=0.0 use_confirmed_tape:=false debug:=false finish_odom_extension_m:=0.50 filter_rear_lane_jumps:=true
lane_lookahead_per_mps:=1.4 lane_rear_uphill:=false race_steer_mode:=single` (code be564cb).
Cameras at the start_all defaults (the N60s ignore EXPOSURE/GAIN). Battery moved off the IMU (it bent the heading 26 deg in 6 m).
Odometry E1 only (reads ~2.5 % short, hence 27.9 for the 28.08 tape position). Stage: front bumper at the start line, centred.
