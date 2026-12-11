# Event 4: the 2026-12-11 08:14 camera + LiDAR dock run (team video: car ends in the pocket)

For Johnny, to carry into the final Event 4 code. Written by Claude (desktop) from the run log
`johnny/test_logs/2026-12-11_event4_alice/run_0811/` and the live readings taken during the run.
The team has a video of this run showing the car finishing inside the U pocket.

## Read this first: what the log says

The car ended in the pocket, but **the Trader never entered DOCK and never beeped** (`beeps None`,
`visited []`). A trade only counts with the beep, so this run as logged would score **no trade** in a heat.

| t (s) | Trader state | Map pose (x, y, yaw rad) | clear_ahead (m) |
|---|---|---|---|
| 0.2 | DOCK_WAIT_PERCEPTION (waiting for post tags) | 8.41, 8.38, -2.356 | 0.91 |
| 12.2 | GO_TO_POST (perception timeout -> next post: goal = post_2 staging (-8.47, 8.47)) | 8.41, 8.38, -2.356 | 0.92 |
| 15-18 | safety stop at the wall | 7.95, 7.88, -2.25 | 0.05-0.06 |
| 18.9-43.4 | REORDER / GO_TO_POST loop, held by the safety stop | 7.80-8.08, 7.88-8.05, -2.19..-2.24 | 0.02-0.07 |
| 45 | GO cap (`--max-s 45`) stops + disarms | 8.16, 7.72, -2.08 | |

- Car pulled into the pocket while turning toward post 2, not by the DOCK creep. The LiDAR safety stop (creep 0.15)
  held it at 2-7 cm from the back wall, which is why it looked "parked".
- No post fit all run: the camera seed tried 3 times, 0 fits. The Pi was overloaded (load average 15 on 4 cores; the tag
  node alone ~117 % CPU at full size / full rate), and the tracker logged map<-laser TF lags of 0.15-0.17 s, which is
  right at the game adapter's 0.15 s cutoff for using a scan (`game_adapter.fit_scan`). Fixed after the run in
  **1ed3781** (tag node 5 Hz + half-size decode, ~27 ms/frame); not yet re-run in a dock.
- To make it a real trade: the Trader must reach DOCK (needs post fits) and beep. Next run: start ~2 m out (every earlier
  dock test started 1.6-4 m out; this one started 0.69 m out, inside the 0.80 m staging point).

## Exact settings of the 08:14 run

**Code:** Pi on `johnny/dev` **5ee9b49** (camera seed 8c22212 + watchdog aefff1d). Packages built: robot_perception,
robot_bringup. Sensors: `stop_all.sh` then `NO_DASHBOARD=1 start_all.sh` (LiDAR, lidar_tf, scan_filter, cameras).

**Run files:**
```
MATCH_FORCE=1 bash ~/ETE-4851-Project/johnny/event4/e4_start.sh 8.41 8.38 -135 alice
E4_MAX_S=45 bash ~/ETE-4851-Project/johnny/event4/e4_go.sh
```
(`MATCH_FORCE=1` because the Pi battery read 22 %. GO was sent from the desktop session at Johnny's "--go".)

**Launch lines e4_start.sh ran:**
```
T1: ros2 launch robot_bringup car.launch.py surface:=grass safety_creep_mps:=0.15
T2: ros2 launch robot_bringup game_car.launch.py camera_post_seed:=true start_x:=8.41 start_y:=8.38 start_yaw:=-2.3562 post_localize:=true beeper_dry_run:=false tracker_scan_topic:=/scan_filtered tracker_post_margin:=0.6
T3: TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple
GO: python3 johnny/event3/game_go.py --go --max-s 45
Camera: python3 johnny/event4/post_tag_node.py   (+ johnny/cameras/front_watchdog.sh now: cameras restarted FRONT ONLY)
```

**Base node (T1 log line):** grass, top 1.51 m/s, min radius 0.397 m, min throttle 0.26, safety True (creep 0.15 m/s), heading hold off.

**Start pose (from the camera tag, car not moved):** tag centre at x 0.893 m, y -0.027 m in base_link (0.72 m from the lens).
Back wall 0.893 m ahead -> car centre 0.69 m out from the post_1 opening, 2.7 cm left of the centreline, facing into the
pocket. Map: post_1 opening (7.907, 7.907), outward (0.707, 0.707), yaw -2.3562 ->
start = opening + 0.69 x outward + 0.027 x left = **(8.41, 8.38), -135 deg**.

**Practice post tag:** ArUco **DICT_4X4_50, id 10, printed inverted** (white border; needs `detectInvertedMarker`),
white square **4.5 in = 0.1143 m**, on the inside face of the pocket back wall, centred. Not an AprilTag.

**post_tag_node.py at 5ee9b49** (the run): full 1280x720 JPEG, every frame (measured 3.4-5.5 fps under the load, 180-280 ms/frame),
ArUco 4x4_50 + inverted, tag 0.1143 m, camera from `johnny/config/camera_geometry.json` front (J33): focal 454.2 x 444.4 px at 640 wide,
lens_x 0.17 m, tilt 6.3 deg down, solvePnP IPPE_SQUARE; output `/perception/post_tags_camera` = tag centre (x, y) in base_link.
Since 1ed3781 the default is `--max-hz 5` + half size; `--full --max-hz 30` gives the 08:14 behaviour back (not recommended: CPU).

**PostLocalizer camera seed (post_fit.py, 8c22212):** used only when the normal LiDAR fit of a post fails.
| Setting | Value |
|---|---|
| camera_max_age_s (tag older than the scan by more than this is ignored) | 0.35 s |
| camera_assoc_m (tag must be this close to the predicted back-wall centre) | 1.0 m |
| camera_search_m / camera_search_rad (fit window around the tag) | 0.3 m / 20 deg |
| jump gate for a camera-seeded fit | >= 1.3 m / >= 25 deg |
| normal fit (unchanged) | +-0.5 m / +-12 deg, growing with travel; turn guard 0.2 rad/s |

**Other Trader settings in force (code defaults on 5ee9b49, SHARED_NOTES 12-11 04:45):** dock creep 0.14 m/s; DOCK starts
within 0.20 m / 0.20 rad of staging; no REALIGN inside 0.35 m; beep when the LiDAR fit puts the front wheels inside
(back-wall distance 0.03-0.12 m); tracks > 2 m/s or within 1.3 m of us never block a post; INCOMING 3 s; busy debounce 1 s;
odometry E1 only; EKF heading from the IMU only; grass throttle floor 0.26 straight -> 0.38 at full lock; prestage off.

## To use it in the final Event 4 code

1. Keep the camera seed on (`e4_start.sh` default; `camera_post_seed:=true` in T2 + `post_tag_node.py` running) with the
   1ed3781 CPU cap. Kill switch: `E4_CAMERA=off`.
2. Same T1/T3 lines as above; T2 with the real base pose instead of (8.41, 8.38, -135).
3. Before trusting it in a heat, one dock run from ~2 m out on 1ed3781 or later. Pass = DOCK state, a beep, no wall contact.
   Check `camera seed {...}` in the T2 log (`fit` > 0 means the camera rescued a fit) and the Pi load (`uptime` < ~4).
4. Competition posts: the tag family/IDs on the real posts are not known (STRATEGY.md "pending"). The node only knows
   ArUco 4x4_50; add the family with `--families aruco4x4,36h11` if the organisers use AprilTag 36h11.
5. The front camera hung twice on 12-11 (process alive, no frames). e4_start.sh restarts it front only + a watchdog;
   run stop_all + start_all before Event 2 to get the rear camera back.

Files: `johnny/event4/post_tag_node.py`, `johnny/event4/e4_start.sh`, `johnny/event4/e4_go.sh`,
`johnny/cameras/front_watchdog.sh`, `ros2_ws/src/robot_perception/robot_perception/post_fit.py` (`_camera_fit`),
`ros2_ws/src/robot_bringup/robot_bringup/game_adapter.py` (`camera_post_seed`), tests
`ros2_ws/src/robot_perception/test/test_post_fit_camera_seed.py`.
