#!/bin/bash
# Event 2 race, TERMINAL 2 (after race_start.sh in terminal 1 shows the lane detector started).
# Run ON THE PI:  bash ~/ETE-4851-Project/johnny/race/race_run.sh
#   1. battery line
#   2. live check: front conf ~0.70, offset near 0; turn the car by hand, the IMU number must move. Ctrl+C ends it.
#   3. the race: stage the car (front bumper at the start line, centred), answer y at the referee signal. Ctrl+C = disarm.
# Second heat: run this file again (race_go.py resets the race itself). Log: ~/test_logs/race_<time>.csv + .json.
R=~/ETE-4851-Project
source /opt/ros/lyrical/setup.bash
source $R/ros2_ws/install/setup.bash
python3 $R/johnny/diagnostics/ups_status.py 2>/dev/null | sed -n 2,3p
N=$(pgrep -fc "race_runner")
[ "${N:-0}" -gt 1 ] && { echo "STOP: $N race stacks running. Ctrl+C them all, then bash $R/johnny/race/race_start.sh"; exit 1; }
[ "${N:-0}" -lt 1 ] && { echo "STOP: no race stack. Terminal 1: bash $R/johnny/race/race_start.sh"; exit 1; }
echo "--- live check (Ctrl+C when it looks right) ---"
python3 $R/johnny/race/race_go.py --check
echo
echo "--- race ---"
python3 $R/johnny/race/race_go.py
