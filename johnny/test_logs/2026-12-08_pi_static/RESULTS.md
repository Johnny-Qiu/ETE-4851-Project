# Pi static checks, 2026-12-08 night (car DISARMED and still throughout; LiDAR + cameras unplugged, water damage)

Repo johnny/dev at 73a9ce6 (contains 5db5560), rebuilt. Never armed: no drive/enable true, no game_go.py --go, no race_go.py.
drive/status read "disarmed" at the end of A, B and D.

## A. Event 3 Evader + simple follower (car + game_car beeper_dry_run + events_car role:=evader ccw simple 1.0 typical)
Preflight (`game_go.py --check --wait 150`, first run): 9 OK / 2 FAIL, NOT READY as expected without the LiDAR.
| check | result |
|---|---|
| base node (drive/status) | OK, disarmed, FW9 |
| EKF /odometry/filtered | OK, 25 Hz |
| TF map -> base_link | OK |
| LiDAR /scan | FAIL, 0 Hz (unplugged, expected) |
| tracker perception/tracks | FAIL, no tracks (no LiDAR, expected) |
| game adapter | OK, 25 Hz |
| navigate_to_pose server | OK |
| global costmap (LOS, geofence) | OK |
| event_runner node | OK |
| beeper node | OK |
| CPU load per core | OK, 0.45 |

Errors, first run: every Traceback/ERROR in the logs (beeper_node, game_adapter, tracker_node: ExternalShutdownException
and "process has died") comes after signal_handler(signum=2), i.e. from the shutdown. None during the run.
Params (event_runner / goal_follower): controller simple, goal_follower max_speed 1.0, evader_profile typical,
evader_arrive_still_s 0.4, align_deployment true (event_node turns align off itself when controller is simple: not a bug).
Hide line: "Evader hide (-0.82, 12.47) m [random, seed 1079851172]; place the car at the origin facing -86 deg".
Rerun (20:35, seed 430893733, same hide point): base_node CRASHED (see Problems 1); Nav2 then aborted bringup
("Failed to activate global_costmap because transform from base_link to map did not become available").
Thermal over 10 min (rerun, 60 samples): peak 49.4 C, steady 47.7 C, get_throttled 0x0 throughout; RAM floor 5780 MB available
(first run: 5690 MB). Top 5 CPU (first run, mean / peak per top sample): event_runner 12.9 / 30 %, goal_follower 8.6 / 20 %,
base_node 7.2 / 10 %, game_adapter 6.5 / 18 %, sampler python3 4.3 % (the logging itself).

## B. Event 3 Hunter + MPPI (role:=hunter controller:=mppi), 5 min
Preflight (--wait 150): same as A: 9 OK / 2 FAIL (/scan, tracks). (A first check without --wait ran before Nav2 was up:
gocheck_B_nowait.txt, not a real failure.)
Errors: only shutdown (ExternalShutdownException after SIGINT); events_B/car_B clean.
Params: event_runner controller mppi, role hunter, evader_profile '', align_deployment true; no max_speed param on the
B nodes; controller_server MPPI vx_max 1.51.
/nav2/cmd_vel: no data in 20 s (MPPI idle without a goal). /cmd_vel: 24.8 Hz, published by event_runner.
Thermal: peak 49.9 C, steady 48.2 C, get_throttled 0x0 in all 30 samples, no undervoltage; RAM floor 5529 MB available.
Top 5 CPU: event_runner 12.8 / 20 %, base_node 8.6 / 18 %, game_adapter 5.5 / 18 %, tracker 4.6 / 10 %, planner_server 4.2 / 91 % (spike).

## C. Event 2 lane filter (J32 steps A + C)
Greps: lane_lookahead_per_mps in race_node.py >= 1, filter_rear_lane_jumps in race_car.launch.py >= 2, lane_width in
lane_filter.py >= 1: PASS (C_checks.txt).
~/start_race.sh: present lane_filter:=${LANE}, finish_odom_extension_m:=0.10, filter_rear_lane_jumps:=true.
MISSING: lane_lookahead_per_mps:=1.4 (not edited; the launch default already gives 1.4).
`LANE=true bash ~/start_race.sh`, ros2 param get /race_runner: lane_filter True, lane_lookahead_per_mps 1.4,
finish_odom_extension_m 0.1, filter_rear_lane_jumps True, speed_fraction 0.5. All as required.
base_node crashed in this launch too (Problems 1).

## D. Stationary drift (car.launch.py surface:=grass only, 5 min, after the Problem 1 fix)
| topic | rate | max abs vx | p99 abs vx | end-to-end drift | yaw drift |
|---|---|---|---|---|---|
| /odometry/filtered | 24.7 Hz | 0.0021 m/s | 0.0000 m/s | 0.0000 m (max 0.0001) | -2.20 deg |
| /wheel/odometry | 25.0 Hz | 0.0022 m/s | 0.0000 m/s | 0.0000 m (max 0.0001) | +0.00 deg |
| /imu/data | 25.0 Hz | - | - | - | -2.50 deg |
No IMU heading jumps and no crash in these 5 min. Position does not drift; heading drifts ~0.5 deg/min (gyro-only FW10),
and the EKF follows the IMU. /imu/data angular_velocity.z is always 0 (not filled).

## Final
drive/status disarmed; everything started was stopped; final reading 47.2 C, get_throttled 0x0.

## Problems
1. **base_node crashed on the first IMU heading jump**: `self.get_logger().warn(...)` (base_node.py:233) raises
   `AttributeError: 'RcutilsLogger' object has no attribute 'warn'` on ROS Lyrical (only `.warning` exists). Hit in the
   A rerun, in C and in the first D attempt (D_crashed_run/), seconds after start. On the field it would kill the base node
   mid-run. FIXED in its own commit: `.warn(` -> `.warning(` in base_node.py (2 places), lane_node.py, mjpeg_camera.py;
   robot_hardware tests 33/33 pass. The jumps appeared at startup in 3 launches after 20:35 but not in the first A/B
   runs or the fixed D run: worth watching (imu_jumps in drive/status).
2. `vcgencmd` now needs sudo (/dev/vcio is root-only on this boot), so the first A thermal file has no temperatures; the
   samplers after that used sudo.
3. start_race.sh lacks lane_lookahead_per_mps:=1.4 (harmless today: the default is 1.4).
4. /imu/data angular_velocity is 0, so the EKF can't use a gyro rate from it.
