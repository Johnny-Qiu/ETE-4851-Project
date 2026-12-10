#!/usr/bin/env bash
# simq job (E4N): Event 4 Trader in native CoppeliaSim with the car's simple follower (controller:=simple, prestage 0.8).
# Builds robot_navigation + robot_perception into its own base (default /opt/agv-lyrical/event4-trader, not the Event 3
# install) from REPO (default: this checkout), then runs event_benchmark.py --roles trader --controller simple.
#   python simulation/sim_queue/simq.py submit --owner claude-w93 --name e4n_smoke --timeout 3600 \
#     --wsl "bash simulation/sim_queue/event4_trader_job.sh e4n_smoke --n 2 --seed 20261201"
# Everything after OUTDIR goes to event_benchmark.py (--n N --seed S ...). SKIP_BUILD=1 skips colcon.
# Results: /opt/agv-lyrical/runs/event4_<OUTDIR>/ (result.json, one folder per trader_NN_seedS with match.log, trace).
set -eo pipefail
out="$1"; shift
test -n "$out" || { echo 'usage: event4_trader_job.sh OUTDIR [event_benchmark args]'; exit 2; }
source /opt/agv-lyrical/environment.bash
export PYTHONPATH="$(python3 -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])'):${PYTHONPATH:-}"
repo="${REPO:-/mnt/c/Users/johnn/Projects/ETE-4851-Project}"
base="${E4_BASE:-/opt/agv-lyrical/event4-trader}"
if [ "${SKIP_BUILD:-0}" != 1 ]; then
  cd "$repo/ros2_ws"
  colcon --log-base "$base/colcon-log" build --build-base "$base/build" --install-base "$base/install" \
    --packages-up-to robot_navigation robot_perception robot_hardware robot_bringup --symlink-install --event-handlers console_cohesion+
fi
source "$base/install/setup.bash"
cd "$repo"
echo "source revision $(git -C "$repo" rev-parse --short HEAD 2>/dev/null || echo unknown)"
python3 simulation/coppeliasim/runtime/event_benchmark.py --sim-host "${SIM_HOST:-192.168.86.53}" --roles trader --controller simple \
  --output "/opt/agv-lyrical/runs/event4_$out" "$@"
