#!/bin/bash
# J45 dock drill (fast): Friday Trader line + tracker on /scan_filtered, one practice post.
# Run ON THE PI: bash ~/ETE-4851-Project/johnny/event4/j45_tools/j45_dock.sh [extra car.launch args, e.g. safety:=false]
# Needs start_all.sh sensors (lidar, lidar_tf, scan_filter). Stops the dashboard (it holds the Nucleo port).
# Car ~1.6-2.5 m straight out from the post opening, facing it (prestage is off by default since bd57a69).
# Aborts with nothing armed if the LiDAR front slice is blind or the post is not found. See README.md.
D=$(cd "$(dirname "$0")" && pwd)
T0=$(date +%s.%N); ts() { printf '[%5.1fs] %s\n' "$(echo "$(date +%s.%N) - $T0" | bc)" "$*"; }
source /opt/ros/lyrical/setup.bash; source ~/ETE-4851-Project/ros2_ws/install/setup.bash
cd ~/ETE-4851-Project
P=$(cat ~/logs/dashboard.pid 2>/dev/null); [ -n "$P" ] && kill -INT -- -$P 2>/dev/null
for t in T3 T2 T1; do P=$(cat /tmp/j45_$t.pid 2>/dev/null); [ -n "$P" ] && kill -TERM -- -$P 2>/dev/null; done
pgrep -f "base_node|ekf_node|event_node|game_adapter|event_runner|beeper_node|tracker_node|goal_follower|planner_server|map_server" | while read p; do kill -TERM $p; done
pgrep -f scan_filter_node >/dev/null || { ts "scan_filter NOT running: abort"; exit 1; }
B=$(python3 $D/gapcheck2.py 2>/dev/null | head -1 | grep -o "valid [0-9]*" | cut -d" " -f2)
[ "${B:-0}" -ge 100 ] || { ts "LiDAR laser-frame +120..+180 deg slice blind (valid ${B:-0}): check the window/bracket. abort"; exit 1; }
ts "stopped old stack; locating post"
rm -f /tmp/j45_start.sh /tmp/post_rel.json
python3 $D/wherepost_q.py 2>&1 | grep -v "^\[INFO"
python3 $D/j45start.py > /tmp/j45start.out 2>&1; OK=$?; tail -1 /tmp/j45start.out
[ $OK -eq 0 ] && [ -s /tmp/j45_start.sh ] || { ts "post not found / start pose failed: abort (nothing armed)"; exit 1; }
ts "start pose set; launching T1-T3"
. /tmp/j45_start.sh; cd ~
setsid nohup ros2 launch robot_bringup car.launch.py surface:=grass safety_creep_mps:=0.10 $* > /tmp/j45_T1.log 2>&1 < /dev/null & echo $! > /tmp/j45_T1.pid; sleep 4
setsid nohup ros2 launch robot_bringup game_car.launch.py start_x:=$SX start_y:=$SY start_yaw:=$SYAW post_localize:=true beeper_dry_run:=false tracker_scan_topic:=/scan_filtered > /tmp/j45_T2.log 2>&1 < /dev/null & echo $! > /tmp/j45_T2.pid; sleep 3
TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1 TRADER_NO_REORDER=1 TRADER_LOG_BUSY=1 setsid nohup ros2 launch robot_navigation events_car.launch.py role:=trader controller:=simple > /tmp/j45_T3.log 2>&1 < /dev/null & echo $! > /tmp/j45_T3.pid
sleep 3
ts "launched; GO (--go checks everything except the 1-min CPU average, retries until ready)"
python3 $D/trackrec.py & REC=$!
for i in 1 2 3 4 5 6; do
  timeout 130 python3 ~/ETE-4851-Project/johnny/event3/game_go.py --go --max-s 90 > /tmp/j45_go.log 2>&1
  grep -q "NOT READY" /tmp/j45_go.log || break
  ts "GO try $i not ready: $(grep FAIL /tmp/j45_go.log | cut -c8-40 | tr -s ' ' | tr '\n' ';')"
done
grep -E "TF map|Stopping|DONE|disarm|arm:" /tmp/j45_go.log | cut -c1-160
ts "run over"
python3 $D/runlog.py $(ls -t ~/logs/game_go_*.jsonl | head -1) | tail -n +4 | cut -c1-200
wait $REC
echo "--- why the Trader said busy:"; grep -h "trader busy" /tmp/j45_T3.log | sed "s/.*\[trader busy\]/  /" | head -15
echo "--- non-post tracks within 2.2 m of the opening (or moving), first sighting of each:"
awk '!seen[$2]++' /tmp/j45_tracks.txt | head -12
LOGD=~/ETE-4851-Project/johnny/event4/test_logs/$(date +%Y-%m-%d)_j45/j45_$(date +%H%M); mkdir -p $LOGD
cp /tmp/j45_tracks.txt /tmp/j45_T1.log /tmp/j45_T2.log /tmp/j45_T3.log $(ls -t ~/logs/game_go_*.jsonl | head -1) $LOGD/; ts "logs in $LOGD"
