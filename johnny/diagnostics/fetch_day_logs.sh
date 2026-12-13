#!/bin/bash
# Copy every log of one day from the Pi to the laptop (run on the laptop, Git Bash, repo root):
#   bash johnny/diagnostics/fetch_day_logs.sh 2026-12-11
# Small logs (game runs, race, tug, run folders, event logs) go into the repo under
#   johnny/test_logs/<day>_competition_day/pi/ ; LiDAR bags (mcap, large) go OUTSIDE the repo to ../data/<day>_competition_archive/bags/ (+ a Pi system snapshot in pi_system/).
# Then it rebuilds the run index: johnny/test_logs/<day>_competition_day/RUNS.md (johnny/diagnostics/day_runs_index.py).
set -u
DAY=${1:?usage: fetch_day_logs.sh YYYY-MM-DD}
D8=${DAY//-/}
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
OUT=$ROOT/johnny/test_logs/${DAY}_competition_day/pi
BAGS=$ROOT/../data/${DAY}_competition_archive/bags
mkdir -p "$OUT/game_runs" "$OUT/race" "$OUT/tug" "$OUT/run_folders" "$OUT/event_logs" "$BAGS"
SSH="-o ConnectTimeout=40"
echo "game runs";   scp -q $SSH "swerve:logs/game_go_${D8}_*.jsonl" "$OUT/game_runs/" 2>/dev/null
echo "race";        scp -q $SSH "swerve:test_logs/race_${D8}_*" "$OUT/race/" 2>/dev/null
echo "tug";         scp -q $SSH "swerve:test_logs/tug_${D8}_*" "$OUT/tug/" 2>/dev/null
echo "run folders"; scp -q -r $SSH "swerve:ETE-4851-Project/johnny/test_logs/${DAY}_*" "$OUT/run_folders/" 2>/dev/null
echo "event logs";  scp -q $SSH "swerve:logs/event_*.log" "swerve:logs/*launch*.log" "$OUT/event_logs/" 2>/dev/null
# Pi system snapshot (private archive, never the repo): calibration, driver source, start-up setup, package lists,
# unpushed Pi commits. No Wi-Fi passwords, SSH keys or Tailscale state are copied.
SYS=$ROOT/../data/${DAY}_competition_archive/pi_system
mkdir -p "$SYS"
echo "pi system snapshot -> $SYS"
ssh $SSH swerve 'cd ~; tar czf /tmp/pi_home_extras.tgz --exclude="lidar_ws/build" --exclude="lidar_ws/install" --exclude="lidar_ws/log" \
  robot_nav_calibration.json start_race.sh imu_logs imu_mag_log.py lidar_ws .bashrc .profile ETE-4851-Project/servo_grass.csv 2>/dev/null;
  { echo "== uname"; uname -a; echo "== os"; cat /etc/os-release; echo "== ros"; echo $ROS_DISTRO; ls /opt/ros;
    echo "== crontab"; crontab -l 2>&1; echo "== user services"; systemctl --user list-unit-files --state=enabled 2>&1;
    echo "== system services (enabled)"; systemctl list-unit-files --state=enabled 2>&1 | head -80;
    echo "== udev rules"; ls -l /etc/udev/rules.d; for f in /etc/udev/rules.d/*.rules; do echo "-- $f"; cat "$f"; done;
    echo "== serial by-id"; ls -l /dev/serial/by-id /dev/v4l/by-id 2>&1; echo "== groups"; id;
    echo "== git"; cd ~/ETE-4851-Project && git status -sb && git log --oneline -5 && git log origin/johnny/dev..HEAD --oneline; } > /tmp/pi_system.txt 2>&1;
  dpkg -l > /tmp/pi_dpkg.txt 2>/dev/null; pip3 list --format=freeze > /tmp/pi_pip.txt 2>/dev/null;
  cd ~/ETE-4851-Project && git bundle create /tmp/pi_unpushed.bundle origin/johnny/dev..HEAD 2>/dev/null; true'
scp -q $SSH swerve:/tmp/pi_home_extras.tgz swerve:/tmp/pi_system.txt swerve:/tmp/pi_dpkg.txt swerve:/tmp/pi_pip.txt "$SYS/" 2>/dev/null
scp -q $SSH swerve:/tmp/pi_unpushed.bundle "$SYS/" 2>/dev/null && echo "  unpushed Pi commits: $SYS/pi_unpushed.bundle"
python "$ROOT/johnny/diagnostics/day_runs_index.py" "$ROOT" "$DAY" > "$ROOT/johnny/test_logs/${DAY}_competition_day/RUNS.md"
echo "index: johnny/test_logs/${DAY}_competition_day/RUNS.md"
# Bags last (GBs over the school link): NO_BAGS=1 skips them; already-copied folders are skipped on a re-run.
if [ "${NO_BAGS:-0}" != 1 ]; then
  echo "bags (large, outside the repo) -> $BAGS"
  for b in $(ssh $SSH swerve "cd test_logs && ls -d e3_* e4_* j3* j4* 2>/dev/null"); do
    [ -d "$BAGS/$b" ] && continue
    ssh $SSH swerve "tar cf - -C test_logs $b" | tar xf - -C "$BAGS" && echo "  $b"
  done
fi
du -sh "$OUT" "$BAGS"
