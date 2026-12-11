#!/bin/bash
# Event 2 race, TERMINAL 1 (Friday 2026-12-11 FINAL, the "most perfect run" 09:05: race_20261211_085403, 35.3 s).
# Run ON THE PI:  bash ~/ETE-4851-Project/johnny/race/race_start.sh
# Then TERMINAL 2: bash ~/ETE-4851-Project/johnny/race/race_run.sh
# Does: Pi battery check (>= 30 % unless MATCH_FORCE=1 on a charger), stops any old race stack (only ONE may run:
# 12-11 two stacks at once refused the start), restarts the cameras (no LiDAR, no dashboard), then runs the final
# race line in the foreground. Ctrl+C here stops the race stack.
# Line notes (docs/FRIDAY_CARD.md Event 2, SHARED_NOTES 2026-12-11 08:55-09:10):
#   course_length_m 27.9      E1-only odometry reads ~2.5 % short: 28.08 overshot the top tape 30 in, 27.6 stopped short.
#   race_steer_mode single    front axle uphill, rear axle on the return (be564cb); smoother than 4WS.
#   lane_rear_uphill false    the sun-facing rear camera does not steer the climb (be564cb).
#   finish_odom_extension 0.50  makes sure it crosses the bottom line, then it coasts to a stop.
# Kill switch: RACE_LINE=1210 bash race_start.sh  -> the 12-10 line (28.08, 4WS, rear camera used uphill).
R=~/ETE-4851-Project
source /opt/ros/lyrical/setup.bash
source $R/ros2_ws/install/setup.bash
BAT=$(timeout 10 python3 $R/johnny/diagnostics/ups_status.py 2>/dev/null)
PCT=$(echo "$BAT" | grep -o "Battery : *[0-9]*" | grep -o "[0-9]*$")
echo "battery: ${PCT:-??} %  $(echo "$BAT" | grep '^State' | cut -c11-)"
if [ -n "$PCT" ] && [ "$PCT" -lt 30 ] && [ "${MATCH_FORCE:-0}" != 1 ]; then
  echo "STOP: Pi battery under 30 % (it died at 21 % under load on 12-11). Charge, or MATCH_FORCE=1 if on the charger."
  exit 1
fi
OLD=$(pgrep -f "ros2 launch robot_bringup race_car.launch.py")
if [ -n "$OLD" ]; then
  echo "stopping the old race stack (pid $OLD)"; kill -INT $OLD; sleep 4
  pgrep -f "race_runner|lane_node" >/dev/null && { echo "old race nodes still up, killing"; pkill -INT -f "race_runner|lane_node"; sleep 2; }
fi
bash $R/johnny/stop_all.sh
NO_DASHBOARD=1 NO_LIDAR=1 bash $R/johnny/start_all.sh
sleep 3
echo "launching the FINAL race line (Ctrl+C here stops it). Terminal 2: bash $R/johnny/race/race_run.sh"
if [ "${RACE_LINE:-final}" = 1210 ]; then
  exec ros2 launch robot_bringup race_car.launch.py course_length_m:=28.08 speed_fraction:=0.8 lane_filter:=true heading_fallback:=true tile_seams:=true target_overshoot_m:=0.0 use_confirmed_tape:=false debug:=false finish_odom_extension_m:=0.50 filter_rear_lane_jumps:=true lane_lookahead_per_mps:=1.4
fi
exec ros2 launch robot_bringup race_car.launch.py course_length_m:=27.9 speed_fraction:=0.8 lane_filter:=true heading_fallback:=true tile_seams:=true target_overshoot_m:=0.0 use_confirmed_tape:=false debug:=false finish_odom_extension_m:=0.50 filter_rear_lane_jumps:=true lane_lookahead_per_mps:=1.4 lane_rear_uphill:=false race_steer_mode:=single
