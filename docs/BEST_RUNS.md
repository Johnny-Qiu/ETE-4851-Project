# Best runs so far: the Friday fallback

No code lock: code keeps changing until the event. This file records, per event, the best run on the real car
and the exact commit + launch lines that produced it, so we can roll back to it (`git checkout <commit> -- <paths>`,
rebuild) if a later change is worse. Update it whenever a run beats the current entry.

Pi commit for every 2026-12-10 evening run: **e02dcd1** (johnny/dev). Logs: `johnny/event4/test_logs/2026-12-10_evening`,
`johnny/test_logs/2026-12-10_evening_event3` (committed on the Pi).

## Event 4 (Trader): 08:14 camera + LiDAR run, 2026-12-11 (team video: car ends in the pocket), commit 5ee9b49
Full write-up + every setting: **docs/EVENT4_CAMERA_DOCK_0814.md**. Run files:
`MATCH_FORCE=1 bash johnny/event4/e4_start.sh 8.41 8.38 -135 alice` + `E4_MAX_S=45 bash johnny/event4/e4_go.sh`
(T2 adds `camera_post_seed:=true`, T1 creep 0.15, tracker on /scan_filtered, post margin 0.6). Start 0.69 m out from post_1.
Result in the log: no post fit (Pi overloaded, fixed 1ed3781), **no DOCK state, no beep**; it rolled into the pocket on
GO_TO_POST toward post 2 and the safety stop held it 2-7 cm from the back wall until the 45 s cap. Logs:
johnny/test_logs/2026-12-11_event4_alice/run_0811.

## Event 4 (Trader): best = J45 2026-12-11 02:22, commit 8b1d710 + e5bf28f (scan filter, margin 0.18)
Sensors from start_all.sh (incl. scan_filter_node), dashboard off. Script: Pi /tmp/j45v3.sh.
```
T1: ros2 launch robot_bringup car.launch.py surface:=grass safety_creep_mps:=0.10
T2: ros2 launch robot_bringup game_car.launch.py start_x:=9.456 start_y:=9.580 start_yaw:=-2.3593 post_localize:=true beeper_dry_run:=false tracker_scan_topic:=/scan_filtered
T3: TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple
```
(start_x/y/yaw fitted from the LiDAR so the practice post = post_1.) Result: false "post occupied" 6 s (was 16-40 s
without the filter), STAGE_STOP 7.9 s, docked, brief stall ~0.43 m out, safety stop at clear_ahead 0.10-0.12 m
(tape ~4 in), no contact, **no beep**. Then REORDER (blocked by the safety stop).
Previous best: J45 run A 2026-12-10 22:23 (e02dcd1, no filter): 16 s false wait, docked, safety stop 0.09 m, no beep.
Safety off (02:27, 8b1d710): stalled turning near staging, REORDERED and drove off to the next post: worse.
Safety off + min_moving_throttle_grass 0.35 (02:32, 9d577ba): no stalls, but a false "post occupied" at 0.9 s sent it
on a wide wait loop; reached staging at 37 s, cut by the 40 s cap. No beep. Not better than 02:22.
**Rollback for Event 4 = 02:22 settings: min_moving_throttle_grass 0.21, safety on.** (0.35 is committed now.)

## Event 3 Hunter: best = 2026-12-11 06:57 run (Johnny: "flawlessly following me"), code >= 7e22cf4 (block fix)
Run files (Pi): sensors `NO_DASHBOARD=1 NO_CAMERAS=1 bash ~/ETE-4851-Project/johnny/start_all.sh`, then
`E3_LAYOUT=ccw bash ~/ETE-4851-Project/johnny/event3/e3_start.sh hunter` (READY, disarmed), GO `bash ~/ETE-4851-Project/johnny/event3/e3_go.sh`.
= car.launch surface:=grass; game_car start_yaw 0 beeper_dry_run false tracker_max_range 12 tracker_far_min_points 2
tracker_field_half_m 15.24 tracker_scan_topic:=/scan_filtered; events_car role hunter block_layout ccw controller simple max_speed 1.2.
Result: still 60 s, dropped the misplaced left block after ~1 s, went right toward the hidden bag, then locked on Johnny
(a person = a robot to the LiDAR), chased and fired 2 shots at 0.52 / 0.24 m. Logs on the Pi: ~/logs/game_go_20261211_065753.jsonl,
~/ETE-4851-Project/johnny/test_logs/2026-12-11_event3_t3c_hidden/run_0655/, bag ~/test_logs/e3_t3c_hidden_0655 (mcap 47 MB).
Earlier 05:21 (before the block fix): parked box 3/3 shots at 0.42/0.33/0.31 m. Needs: Pi battery >= 30 % (the run files refuse below),
buzzer test heard, real blocks on the typed coin flip, car exactly on the centre facing +x.

## Event 3 Hunter (previous best): J30, 2026-12-10 23:18, commit e02dcd1 (+ game_go 5 s listen, 2026-12-10)
```
T1: ros2 launch robot_bringup car.launch.py surface:=grass
T2: ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24
T3: ros2 launch robot_navigation events_car.launch.py role:=hunter block_layout:=ccw controller:=simple max_speed:=1.2
```
Result: still 60 s, mostly spiral search, headed for the box, 14 m driven at up to 1.1 m/s, **0 beeps**; ended at
102.7 s with evader_extracted (the box crossed into the opposite quarter seen from the start spot). Clutter filter
OFF (J36(c) not passed: 3 fixed clutter spots 10-12 m out, walker never tracked; postponed).

## Event 3 Evader: no run yet (J29 pending)
