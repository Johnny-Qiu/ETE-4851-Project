#!/usr/bin/env bash
# simq job: rebuild the Event 3 ROS install (/opt/agv-lyrical/event3-friday, symlinked to this repo) and run Codex's
# Friday batch (simulation/coppeliasim/runtime/event3_friday_batch.py). Everything after OUTDIR goes to the batch.
#   python simulation/sim_queue/simq.py submit --owner claude-planner --name ev_simple_typ --timeout 5400 \
#     --wsl "bash simulation/sim_queue/event3_friday_job.sh planner_1208 --roles evader --controllers simple \
#            --evader-profiles typical --heights-cm 17 30 --n 6"
# Results: /opt/agv-lyrical/runs/event3_friday_<OUTDIR>/ (event3_friday_nNN.json + one folder per match).
# SKIP_BUILD=1 skips the colcon build.
set -eo pipefail
out="$1"; shift
test -n "$out" || { echo 'usage: event3_friday_job.sh OUTDIR [batch args]'; exit 2; }
source /opt/agv-lyrical/environment.bash
export PYTHONPATH="$(python3 -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])'):${PYTHONPATH:-}"
repo=/mnt/c/Users/johnn/Projects/ETE-4851-Project
base=/opt/agv-lyrical/event3-friday
if [ "${SKIP_BUILD:-0}" != 1 ]; then
  cd "$repo/ros2_ws"
  colcon --log-base "$base/colcon-log" build --build-base "$base/build" --install-base "$base/install" \
    --packages-up-to robot_navigation robot_perception --symlink-install --event-handlers console_cohesion+
fi
source "$base/install/setup.bash"
cd "$repo"
echo "source revision $(git -C "$repo" rev-parse --short HEAD 2>/dev/null || echo unknown)"
python3 simulation/coppeliasim/runtime/event3_friday_batch.py --sim-host "${SIM_HOST:-192.168.86.53}" \
  --output "/opt/agv-lyrical/runs/event3_friday_$out" "$@"
