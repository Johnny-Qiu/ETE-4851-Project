#!/bin/bash
# EVENT 4 (Trader) GO, after e4_start.sh printed READY. Arms and starts the heat; the car stops itself after 190 s.
# Ctrl+C = /game/reset + disarm. Afterwards copies the run's logs to johnny/test_logs/<date>_event4_<tag>/run_HHMM/.
R=~/ETE-4851-Project
source /opt/ros/lyrical/setup.bash; source $R/ros2_ws/install/setup.bash
TAG=$(cat /tmp/e4_tag 2>/dev/null || echo run); STAMP=$(cat /tmp/e4_stamp 2>/dev/null || date +%H%M)
. $R/johnny/go_guard.sh e4 || { echo 'ABORT: not armed'; exit 1; }
python3 $R/johnny/event3/game_go.py --go --ask --max-s ${E4_MAX_S:-190}
for t in WD CAM; do P=$(cat /tmp/e4_$t.pid 2>/dev/null); [ -n "$P" ] && kill -INT -- -$P 2>/dev/null; done   # camera watchdog + tag node
LOGD=$R/johnny/test_logs/$(date +%Y-%m-%d)_event4_$TAG/run_$STAMP; mkdir -p $LOGD
cp /tmp/e4_lines.txt /tmp/e4_CAM.log /tmp/e4_T1.log /tmp/e4_T2.log /tmp/e4_T3.log $(ls -t ~/logs/game_go_*.jsonl | head -1) $(ls -t ~/test_logs/goal_follower_*.csv 2>/dev/null | head -1) $LOGD/ 2>/dev/null
echo "bag: ~/test_logs/e4_${TAG}_$STAMP" > $LOGD/BAG_PATH.txt
python3 $R/johnny/event4/j45_tools/runlog.py $(ls -t ~/logs/game_go_*.jsonl | head -1) 2>/dev/null | tail -n +4 | cut -c1-160 | tail -40
echo "logs in $LOGD (tell Claude: done)"
