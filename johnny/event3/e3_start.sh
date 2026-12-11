#!/bin/bash
# Event 3 grass test: start the Friday stack (car stays DISARMED) and wait for READY. Then GO with e3_go.sh.
# Run ON THE PI: bash ~/ETE-4851-Project/johnny/event3/e3_start.sh hunter|evader [tag]
# Needs start_all.sh sensors (lidar, lidar_tf, scan_filter). Stops the dashboard and any old ROS stack first.
# Tracker on /scan_filtered (grass-dot filter). Car on the field centre, facing +x (start_yaw 0). Blocks ccw.
# Blocks: E3_LAYOUT=cw for the mirror flip (default ccw). Speeds: Hunter 1.2 until J44 passes 1.6, Evader 1.2 (Friday card). Override: E3_SPEED=1.6 bash e3_start.sh hunter
# Evader profile: johnny (default since 12-11 13:00: hide at once, still 1 min, dodge in the start quadrant, 2:00 -> diagonal zone);
#   E3_EVADER_PROFILE=typical = the simulated v10 Evader (leaves at the first good chance).
ROLE=${1:?hunter or evader}; TAG=${2:-$ROLE}; SPEED=${E3_SPEED:-1.2}; LAYOUT=${E3_LAYOUT:-ccw}
D=$(cd "$(dirname "$0")" && pwd); R=~/ETE-4851-Project
source /opt/ros/lyrical/setup.bash; source $R/ros2_ws/install/setup.bash
. $R/johnny/match_preflight.sh || { echo "ABORT: preflight failed (nothing armed)"; exit 1; }
P=$(cat ~/logs/dashboard.pid 2>/dev/null); [ -n "$P" ] && kill -INT -- -$P 2>/dev/null
for t in T1 T2 T3 BAG; do for f in /tmp/e3_$t.pid /tmp/e4_$t.pid /tmp/j45_$t.pid; do P=$(cat $f 2>/dev/null); [ -n "$P" ] && kill -INT -- -$P 2>/dev/null; done; done
sleep 2
pgrep -f "base_node|ekf_node|event_node|game_adapter|event_runner|beeper_node|tracker_node|goal_follower|planner_server|map_server|lifecycle_manager|controller_server|bt_navigator" | while read p; do kill -TERM $p 2>/dev/null; done
sleep 2
pgrep -f scan_filter_node >/dev/null || { echo "ABORT: scan_filter not running (run start_all.sh)"; exit 1; }
B=$(python3 $R/johnny/event4/j45_tools/gapcheck2.py 2>/dev/null | head -1 | grep -o "valid [0-9]*" | cut -d" " -f2)
echo "LiDAR front-left slice valid returns: ${B:-0} (blind if < 100)"
[ "${B:-0}" -ge 100 ] || echo "WARNING: LiDAR front-left slice looks blind: check the window/bracket before arming"
STAMP=$(date +%H%M); echo "$TAG" > /tmp/e3_tag; echo "$STAMP" > /tmp/e3_stamp
cd ~
setsid nohup ros2 launch robot_bringup car.launch.py surface:=grass > /tmp/e3_T1.log 2>&1 < /dev/null & echo $! > /tmp/e3_T1.pid; sleep 4
if [ "$ROLE" = hunter ]; then
  # Hunter GO = the 1:00 release (E3_HUNTER_GO_AT_S=0: GO at 0:00, then it holds still 63 s first)
  GAME_START_OFFSET_S=${E3_HUNTER_GO_AT_S:-60} setsid nohup ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false tracker_max_range:=12.0 tracker_far_min_points:=2 tracker_field_half_m:=15.24 tracker_scan_topic:=/scan_filtered > /tmp/e3_T2.log 2>&1 < /dev/null & echo $! > /tmp/e3_T2.pid; sleep 3
  setsid nohup ros2 launch robot_navigation events_car.launch.py role:=hunter block_layout:=$LAYOUT controller:=simple max_speed:=$SPEED > /tmp/e3_T3.log 2>&1 < /dev/null & echo $! > /tmp/e3_T3.pid
else
  setsid nohup ros2 launch robot_bringup game_car.launch.py start_yaw:=0.0 beeper_dry_run:=false tracker_scan_topic:=/scan_filtered > /tmp/e3_T2.log 2>&1 < /dev/null & echo $! > /tmp/e3_T2.pid; sleep 3
  setsid nohup ros2 launch robot_navigation events_car.launch.py role:=evader block_layout:=$LAYOUT controller:=simple max_speed:=$SPEED evader_profile:=${E3_EVADER_PROFILE:-johnny} > /tmp/e3_T3.log 2>&1 < /dev/null & echo $! > /tmp/e3_T3.pid
fi
mkdir -p ~/test_logs
setsid nohup ros2 bag record -o ~/test_logs/e3_${TAG}_$STAMP --topics /scan /scan_filtered /tf /tf_static /odometry/filtered /perception/tracks /cmd_vel /beep > /tmp/e3_BAG.log 2>&1 < /dev/null & echo $! > /tmp/e3_BAG.pid
echo "launched $ROLE (max_speed $SPEED, blocks $LAYOUT, tag $TAG); waiting for READY (car stays disarmed)"
bash $R/johnny/nav_lifecycle_fix.sh   # 12-11: brings up a stuck map_server/planner_server itself (no "costmap none yet" wait)
python3 $R/johnny/event3/game_go.py --check --wait 150 2>&1 | grep -v "^\[INFO" | tail -25
grep -h "Evader hide" /tmp/e3_T3.log | tail -1
echo "BUZZER: ros2 topic pub --once /beep std_msgs/msg/Float32 '{data: 0.5}'   (hear it at the car)"
echo "GO when ready (in your own ssh terminal; Ctrl+C there = stop + disarm): bash $D/e3_go.sh"
# GO guard (johnny/go_guard.sh): start pose (field centre, facing +x) + "fresh stack" marker; e3_go.sh refuses without them
echo "0 0 0" > /tmp/e3_pose; touch /tmp/e3_fresh
