#!/bin/bash
# EVENT 4 (Trader) match run file, Friday 2026-12-11. Starts the stack DISARMED and waits for READY; GO = e4_go.sh.
# Run ON THE PI, car on its assigned base, sensors up (start_all.sh):
#   bash ~/ETE-4851-Project/johnny/event4/e4_start.sh X Y HEADING_DEG [tag]
#     X, Y        = base position in metres, field centre = (0,0), +x east, +y north. Posts at (+-7.76, +-7.76).
#     HEADING_DEG = which way the car faces, degrees: 0 = +x (east), 90 = +y (north), 180 = west, -90 = south.
#   e.g. base at the west edge facing the centre: bash e4_start.sh -14.0 0.0 0
# The start pose matters: odometry starts there, and the post fits correct the map from it.
#
# Settings = the Friday card Event 4 line updated with the 12-11 night grass fixes (SHARED_NOTES 04:45):
#   T1 creep 0.15 (dock creep is 0.14 m/s since 12-11; 0.10 stops the dock short), safety ON
#   T2 post_localize ON (sim: 40/40 with it, 0/40 on odometry alone), tracker on /scan_filtered (false "post occupied"
#      16-40 s -> 6 s, J45 02:22), tracker_post_margin 0.6 (post arms were seen as robots in the lane)
#   T3 TRADER_EXIT_BY=180 (always exit before 3:00) + TRADER_BLOCKED_CLOSE=0.1 (robot stuck in a post: go close, beep,
#      move on). Prestage off, crab off, crossing guard off (none passed a car test).
# Kill switches (env in front of the command, one launch only):
#   E4_LOCALIZE=false   map pose jumps (12-11 night: heading jumped once with it on) -> odometry only
#   E4_SAFETY=off       stops ~15 cm short and never beeps -> no LiDAR stop at all (a marshal watches the wall)
#   E4_EXIT_BY=off      must try all four posts even past 3:00
#   E4_STUCK_CLOSE=off  do not creep at a robot sitting in a post
#   E4_FILTER=off       tracker on raw /scan
#   E4_CAMERA=off       no front-camera post tags (camera seed: a failed LiDAR post fit is retried around the tag the
#                       camera sees; docking stays on the LiDAR. On by default since 12-11 08:30, Johnny)
#   E4_BLIND_DOCK=off   no blind dock (on by default since 12-11 10:30, Johnny: when no post fit comes at staging, creep
#                       straight in and beep when the LiDAR stop holds the car at the back wall; trader.py BLIND_DOCK_*)
#   MATCH_FORCE=1       start under 30 % battery (only on a charger/power bank)
X=${1:?usage: e4_start.sh X Y HEADING_DEG [tag]}; Y=${2:?Y missing}; HDG=${3:?HEADING_DEG missing}; TAG=${4:-trader}
R=~/ETE-4851-Project; D=$R/johnny/event4
YAW=$(python3 -c "import math,sys; x,y,h=map(float,sys.argv[1:4]); assert abs(x)<=15.3 and abs(y)<=15.3, 'X/Y outside the field (+-15.24 m)'; print(f'{math.radians(h):.4f}')" "$X" "$Y" "$HDG") \
  || { echo "ABORT: bad start pose '$X $Y $HDG' (numbers; X/Y within +-15.24 m; heading in degrees)"; exit 1; }
source /opt/ros/lyrical/setup.bash; source $R/ros2_ws/install/setup.bash
. $R/johnny/match_preflight.sh || { echo "ABORT: preflight failed (nothing armed)"; exit 1; }

# stop the dashboard (it holds the Nucleo port) and any old stack
P=$(cat ~/logs/dashboard.pid 2>/dev/null); [ -n "$P" ] && kill -INT -- -$P 2>/dev/null
for t in T1 T2 T3 BAG CAM WD; do for f in /tmp/e4_$t.pid /tmp/e3_$t.pid /tmp/j45_$t.pid; do P=$(cat $f 2>/dev/null); [ -n "$P" ] && kill -INT -- -$P 2>/dev/null; done; done
sleep 2
pgrep -f "base_node|ekf_node|event_node|game_adapter|event_runner|beeper_node|tracker_node|goal_follower|planner_server|map_server|lifecycle_manager|controller_server|bt_navigator|race_node" | while read p; do kill -TERM $p 2>/dev/null; done
sleep 2

T1A="surface:=grass safety_creep_mps:=0.15"; [ "${E4_SAFETY:-on}" = off ] && T1A="surface:=grass safety:=false"
SCAN=/scan_filtered; [ "${E4_FILTER:-on}" = off ] && SCAN=/scan
CAMSEED=true; [ "${E4_CAMERA:-on}" = off ] && CAMSEED=false
# Always pass decimals: 12-11 14:45 "0 0 90" -> start_x:=0 (INTEGER) crashed game_adapter (expects DOUBLE) -> no map frame.
X=$(python3 -c "import sys; print(float(sys.argv[1]))" "$X"); Y=$(python3 -c "import sys; print(float(sys.argv[1]))" "$Y")
T2A="camera_post_seed:=$CAMSEED start_x:=$X start_y:=$Y start_yaw:=$YAW post_localize:=${E4_LOCALIZE:-true} beeper_dry_run:=false tracker_scan_topic:=$SCAN tracker_post_margin:=0.6"
T3E=""; [ "${E4_EXIT_BY:-180}" != off ] && T3E="TRADER_EXIT_BY=${E4_EXIT_BY:-180}"
[ "${E4_STUCK_CLOSE:-0.1}" != off ] && T3E="$T3E TRADER_BLOCKED_CLOSE=${E4_STUCK_CLOSE:-0.1}"
[ "${E4_BLIND_DOCK:-on}" != off ] && T3E="$T3E TRADER_BLIND_DOCK=1"
# Near beep (Johnny 12-11 14:40): beep + count a post within 1.0 m of its opening (Johnny 14:50, was 1.5), no dock. E4_NEAR_BEEP=off / =1.5
[ "${E4_NEAR_BEEP:-1.0}" != off ] && T3E="$T3E TRADER_NEAR_BEEP_M=${E4_NEAR_BEEP:-1.0}"
STAMP=$(date +%H%M); echo "$TAG" > /tmp/e4_tag; echo "$STAMP" > /tmp/e4_stamp
{ echo "T1: ros2 launch robot_bringup car.launch.py $T1A"; echo "T2: ros2 launch robot_bringup game_car.launch.py $T2A"
  echo "T3: $T3E ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple"; } | tee /tmp/e4_lines.txt
cd ~
if [ $CAMSEED = true ]; then
  # fresh front-only cameras + watchdog (the front node hangs every 5-12 min; rear is fogged and unused here)
  setsid nohup bash $R/johnny/cameras/front_watchdog.sh now > /tmp/e4_WD.log 2>&1 < /dev/null & echo $! > /tmp/e4_WD.pid
  sleep 9
  setsid nohup python3 $D/post_tag_node.py > /tmp/e4_CAM.log 2>&1 < /dev/null & echo $! > /tmp/e4_CAM.pid
fi
setsid nohup ros2 launch robot_bringup car.launch.py $T1A > /tmp/e4_T1.log 2>&1 < /dev/null & echo $! > /tmp/e4_T1.pid; sleep 4
setsid nohup ros2 launch robot_bringup game_car.launch.py $T2A > /tmp/e4_T2.log 2>&1 < /dev/null & echo $! > /tmp/e4_T2.pid; sleep 3
env $T3E setsid nohup ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple > /tmp/e4_T3.log 2>&1 < /dev/null & echo $! > /tmp/e4_T3.pid
mkdir -p ~/test_logs
setsid nohup ros2 bag record -o ~/test_logs/e4_${TAG}_$STAMP --topics /scan /scan_filtered /tf /tf_static /odom /odometry/filtered /perception/tracks /cmd_vel /beep > /tmp/e4_BAG.log 2>&1 < /dev/null & echo $! > /tmp/e4_BAG.pid
echo "launched Trader from ($X, $Y) heading $HDG deg ($YAW rad), tag $TAG; waiting for READY (car stays disarmed)"
bash $R/johnny/nav_lifecycle_fix.sh   # 12-11: brings up a stuck map_server/planner_server itself (no "costmap none yet" wait)
python3 $R/johnny/event3/game_go.py --check --wait 150 2>&1 | grep -v "^\[INFO" | tail -25
grep -h "min throttle\|creep" /tmp/e4_T1.log | tail -1 | sed 's/^/T1: /'
[ $CAMSEED = true ] && { grep -h "fps" /tmp/e4_CAM.log | tail -1 | sed 's/.*post_tag_camera\]: /CAMERA: /'; grep -h "camera seed" /tmp/e4_T2.log | tail -1 | sed 's/.*game_adapter\]: /T2: /'; } || echo "CAMERA: off"
echo "CHECK: 'TF map -> base_link' above = the real start pose, and T1 shows safety True (creep 0.15) unless E4_SAFETY=off."
echo "BUZZER: ros2 topic pub --once /beep std_msgs/msg/Float32 '{data: 0.5}'   (hear it at the car)"
echo "GO when ready (own ssh terminal; Ctrl+C there = stop + disarm): bash $D/e4_go.sh"
# GO guard (johnny/go_guard.sh): this start pose + "fresh stack" marker; e4_go.sh refuses without them
echo "$X $Y $YAW" > /tmp/e4_pose; touch /tmp/e4_fresh
