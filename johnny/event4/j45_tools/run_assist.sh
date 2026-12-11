#!/bin/bash
# kill an old assist logger by PID file only
[ -f /tmp/dockassist.pid ] && kill "$(cat /tmp/dockassist.pid)" 2>/dev/null
source /opt/ros/lyrical/setup.bash; source ~/ETE-4851-Project/ros2_ws/install/setup.bash; cd ~
python3 /tmp/wherepost4.py 2>&1 | tail -1
T=$(date +%H%M)
setsid nohup python3 /tmp/dockpush_ros.py ~/ETE-4851-Project/johnny/event4/test_logs/2026-12-11_j45/dockassist_$T.csv 240 > /tmp/dockassist.log 2>&1 < /dev/null &
echo $! > /tmp/dockassist.pid
bash /tmp/j45_nl.sh > /tmp/j45_run.out 2>&1
grep -E "GO try|NOT READY|run over" /tmp/j45_run.out | cut -c1-140
ls -t ~/logs/game_go_*.jsonl | head -1
grep -E "^ +[0-9]+\.[0-9]s" /tmp/j45_run.out | head -30
