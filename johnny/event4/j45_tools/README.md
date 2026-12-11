# J45 dock drill tools (2026-12-11 night, Claude for Johnny)

All run **on the Pi** (`ssh swerve@<pi>`), sensors up from `johnny/start_all.sh` (lidar, lidar_tf, scan_filter).

| File | What |
|---|---|
| `j45_dock.sh [car.launch args]` | Whole J45 drill: stop dashboard + old stack, LiDAR blind-slice check, find the post (5 scans), set start pose so the practice post = post_1, launch T1-T3, `game_go --go --max-s 90` (retries if not ready), print the run log, the tracks near the opening, and **why the Trader said "post occupied"**. Logs to `johnny/event4/test_logs/<date>_j45/j45_HHMM/`. About 20 s from start to arm. |
| `wherepost_q.py` / `j45start.py` | Post fit -> `/tmp/post_rel.json` -> `/tmp/j45_start.sh` (SX SY SYAW). |
| `trackrec.py` | Records tracker tracks for 100 s -> `/tmp/j45_tracks.txt`. |
| `runlog.py <game_go_*.jsonl>` | One line per ~3 s of the run (state, pose, v, throttle, safety stop, clearance, beeps). |
| `gapcheck.py` / `gapcheck2.py` | LiDAR returns per 30 deg sector / blind-slice count (laser frame). |
| `lifttest.py`, `fieldcheck2.py` | IMU lift test and scan-filter field check (step 0 / field check of 12-11). |

Drill launch line used (T3 env): `TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 TRADER_NO_REORDER=1 TRADER_LOG_BUSY=1`,
T2 `tracker_scan_topic:=/scan_filtered beeper_dry_run:=false post_localize:=true`, T1 `surface:=grass safety_creep_mps:=0.10`.
`TRADER_NO_REORDER` / `TRADER_LOG_BUSY` are drill-only switches (default off, match behaviour unchanged).

## Added 2026-12-11 night (laptop planner, Johnny on the car)
| File | What |
|---|---|
| `j45_dock_e1.sh` | The drill as last run: no blind-slice check, post_localize:=false, tracker_post_margin:=0.6, safety_creep_mps:=0.15, --max-s 45, bag record, wherepost4 (finds the post out to 4.4 m). |
| `run_assist.sh` | Post find + assist logger (dockpush_ros.py, 240 s) + j45_dock_e1.sh. Push the car in when it stops; tape the gap. |
| `dockpush_ros.py` / `dockpush.py` | Per-scan LiDAR post fit vs odometry vs IMU yaw (ROS topics / raw Nucleo serial: car stack must be off). |
| `encpush.py` / `push1m.py` | Raw E1/E2/X2 counts / /wheel/odometry distance while pushing the car by hand (found E2 = half rate). |
| `yawcmp.py` | IMU vs EKF vs wheel yaw while turning the car by hand (not run yet). |
| `wherepost4.py` | wherepost_q with the search out to 4.4 m. |
