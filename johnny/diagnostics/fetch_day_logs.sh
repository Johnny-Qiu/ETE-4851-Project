#!/bin/bash
# Copy every log of one day from the Pi to the laptop (run on the laptop, Git Bash, repo root):
#   bash johnny/diagnostics/fetch_day_logs.sh 2026-12-11
# Small logs (game runs, race, tug, run folders, event logs) go into the repo under
#   johnny/test_logs/<day>_competition_day/pi/ ; LiDAR bags (mcap, large) go OUTSIDE the repo to ../data/<day>_competition_bags/.
# Then it rebuilds the run index: johnny/test_logs/<day>_competition_day/RUNS.md (johnny/diagnostics/day_runs_index.py).
set -u
DAY=${1:?usage: fetch_day_logs.sh YYYY-MM-DD}
D8=${DAY//-/}
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
OUT=$ROOT/johnny/test_logs/${DAY}_competition_day/pi
BAGS=$ROOT/../data/${DAY}_competition_bags
mkdir -p "$OUT/game_runs" "$OUT/race" "$OUT/tug" "$OUT/run_folders" "$OUT/event_logs" "$BAGS"
SSH="-o ConnectTimeout=40"
echo "game runs";   scp -q $SSH "swerve:logs/game_go_${D8}_*.jsonl" "$OUT/game_runs/" 2>/dev/null
echo "race";        scp -q $SSH "swerve:test_logs/race_${D8}_*" "$OUT/race/" 2>/dev/null
echo "tug";         scp -q $SSH "swerve:test_logs/tug_${D8}_*" "$OUT/tug/" 2>/dev/null
echo "run folders"; scp -q -r $SSH "swerve:ETE-4851-Project/johnny/test_logs/${DAY}_*" "$OUT/run_folders/" 2>/dev/null
echo "event logs";  scp -q $SSH "swerve:logs/event_*.log" "swerve:logs/*launch*.log" "$OUT/event_logs/" 2>/dev/null
echo "bags (large, outside the repo)"
for b in $(ssh $SSH swerve "ls -d test_logs/e3_* test_logs/e4_* 2>/dev/null"); do
  scp -q -r $SSH "swerve:$b" "$BAGS/" 2>/dev/null && echo "  $b"
done
python "$ROOT/johnny/diagnostics/day_runs_index.py" "$ROOT" "$DAY" > "$ROOT/johnny/test_logs/${DAY}_competition_day/RUNS.md"
echo "index: johnny/test_logs/${DAY}_competition_day/RUNS.md"
du -sh "$OUT" "$BAGS"
