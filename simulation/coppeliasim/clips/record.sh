#!/bin/bash
# Record a demo clip of one scenario: whole match with a camera that follows both
# cars, then fast-forward deployment/search, real time from the Evader's flee and
# hold the result 15 s. Demo only: the camera slows the sim (RTF < 1), so the
# harness timing gate fails; use event_benchmark for results.
# Usage: bash simulation/coppeliasim/clips/record.sh <sim-host> <scenario.json> <out.mp4>
set -u
HOST=$1; SC=$2; OUT=$3
source /opt/agv-lyrical/environment.bash
source /opt/agv-lyrical/event3/install/setup.bash
cd "$(dirname "$0")/../../.."
C=simulation/coppeliasim/clips
d=$(mktemp -d /opt/agv-lyrical/runs/clip.XXXXXX); echo "run dir: $d"
python3 $C/capture.py --host "$HOST" --out "$d/frames" > "$d/capture.log" 2>&1 &
cap=$!
sleep 3
python3 simulation/coppeliasim/runtime/event_match.py --sim-host "$HOST" \
  --tuning-file ros2_ws/src/robot_navigation/config/mppi_tuned.json --scenario "$SC" --output "$d/match" > "$d/match.log" 2>&1
wait $cap; cat "$d/capture.log"
python3 $C/encode.py "$d/frames" "$d/match/result.json" "$SC" "$OUT"