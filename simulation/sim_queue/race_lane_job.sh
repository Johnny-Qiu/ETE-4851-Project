#!/usr/bin/env bash
# simq job (C5): Event 2 lane-filter race mode (LaneRace, lane_filter:=true) in native CoppeliaSim with rendered
# cameras through the real LaneDetector. Harness: simulation/sim_queue/race_lane_native.py.
#   python simulation/sim_queue/simq.py submit --owner claude-c5 --name lane84 --timeout 3600 \
#     --wsl "bash simulation/sim_queue/race_lane_job.sh lane84_d045 AGV_Race_28m84_6deg.ttt --speeds 0.5 1.0"
# Everything after SCENE goes to the harness (--speeds, --cases, --steer-delay-s, --pull-deg, --camera-hz ...).
# No colcon build: the harness imports robot_navigation / robot_perception / robot_hardware / robot_description
# from the source tree (sys.path), so it never touches /opt/agv-lyrical/install or any other install base.
# Results: C:\Users\johnn\Projects\_scratch\race_lane_1208\OUT.json (+ OUT_traces/); copy summaries into the repo.
set -eo pipefail
out="$1"; scene="$2"
test -n "$out" -a -n "$scene" || { echo 'usage: race_lane_job.sh OUT SCENE [harness args]'; exit 2; }
shift 2
source /opt/agv-lyrical/environment.bash
export PYTHONPATH="$(python3 -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])'):${PYTHONPATH:-}"
repo=/mnt/c/Users/johnn/Projects/ETE-4851-Project
dest=/mnt/c/Users/johnn/Projects/_scratch/race_lane_1208
mkdir -p "$dest"
cd "$repo"
echo "source revision $(git -C "$repo" rev-parse --short HEAD 2>/dev/null || echo unknown)"
python3 simulation/sim_queue/race_lane_native.py --sim-host "${SIM_HOST:-192.168.86.53}" \
  --scene "simulation/coppeliasim/scenes/$scene" --output "$dest/$out.json" "$@"
