#!/bin/bash
# Runs the wide-camera test at each size, one after another, and prints a summary (johnny/dev).
#   bash test_wide_cameras.sh            # 1024x576, 1280x720, 1920x1080
#   SIZES="1280x720" bash test_wide_cameras.sh
# Stop every other camera script first. Each size: start cameras, wait 8 s, measure 15 s, stop.
HERE=$(cd "$(dirname "$0")" && pwd)
SIZES=${SIZES:-"1024x576 1280x720 1920x1080"}
LOG=~/logs/wide_camera_test_$(date +%Y%m%d_%H%M%S).txt; mkdir -p ~/logs
for s in $SIZES; do
  W=${s%x*}; H=${s#*x}
  echo "=================== $s ===================" | tee -a "$LOG"
  WIDTH=$W HEIGHT=$H setsid bash "$HERE/start_cameras_wide.sh" > /tmp/wide_cam_$s.log 2>&1 &
  PG=$!
  sleep 8
  WIDE=1 bash "$HERE/measure_cameras.sh" 15 2>&1 | tee -a "$LOG"
  echo "-- camera node lines:" | tee -a "$LOG"
  grep -E 'fps,|WARN|ERROR|Error|cannot' /tmp/wide_cam_$s.log | tail -4 | tee -a "$LOG"
  kill -INT -- -"$PG" 2>/dev/null; sleep 3; kill -KILL -- -"$PG" 2>/dev/null; sleep 1
done
echo "Saved to $LOG"
