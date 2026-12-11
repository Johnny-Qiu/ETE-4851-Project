#!/bin/bash
# Event 3 GO (after e3_start.sh printed READY). Checks everything, then asks y/n (like the race): y arms and starts at
# once (no start scan in the johnny Evader, so the car moves right away); Ctrl+C = /game/reset + disarm.
# Afterwards copies the run's logs into johnny/test_logs/<date>_event3_<tag>/ (the bag stays in ~/test_logs/).
R=~/ETE-4851-Project
source /opt/ros/lyrical/setup.bash; source $R/ros2_ws/install/setup.bash
TAG=$(cat /tmp/e3_tag 2>/dev/null || echo run); STAMP=$(cat /tmp/e3_stamp 2>/dev/null || date +%H%M)
. $R/johnny/go_guard.sh e3 || { echo 'ABORT: not armed'; exit 1; }
python3 $R/johnny/event3/game_go.py --go --ask
LOGD=$R/johnny/test_logs/$(date +%Y-%m-%d)_event3_$TAG/run_$STAMP; mkdir -p $LOGD
cp /tmp/e3_T1.log /tmp/e3_T2.log /tmp/e3_T3.log $(ls -t ~/logs/game_go_*.jsonl | head -1) $(ls -t ~/test_logs/goal_follower_*.csv 2>/dev/null | head -1) $LOGD/ 2>/dev/null
echo "bag: ~/test_logs/e3_${TAG}_$STAMP" > $LOGD/BAG_PATH.txt
echo "logs in $LOGD (tell Claude: done)"
