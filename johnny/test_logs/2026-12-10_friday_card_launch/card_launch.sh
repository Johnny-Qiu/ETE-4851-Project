#!/usr/bin/env bash
# Headless launch of every ros2 launch line in docs/FRIDAY_CARD.md (johnny/dev snapshot in ./src), no car, no simulator.
# Each line runs ~14 s on its own ROS domain; prints the nodes that came up and error lines. Own PIDs only.
set -o pipefail
source /opt/agv-lyrical/environment.bash
here=$(cd "$(dirname "$0")" && pwd); repo=$here/src; base=/opt/agv-lyrical/crab-card-check
cd "$repo/ros2_ws"
colcon --log-base "$base/colcon-log" build --build-base "$base/build" --install-base "$base/install" \
  --symlink-install --event-handlers console_cohesion+ > "$base.build.log" 2>&1 || { tail -30 "$base.build.log"; exit 1; }
source "$base/install/setup.bash"
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1
fakehome=$base.home; mkdir -p "$fakehome"; ln -sfn "$repo" "$fakehome/ETE-4851-Project"   # the Pi's ~/ETE-4851-Project
grep -E '^([A-Z_]+=[^ ]+ )*ros2 launch ' "$repo/docs/FRIDAY_CARD.md" | tr -d '' | sed 's/ *$//' > "$base.lines"
i=0
while IFS= read -r line; do
  i=$((i+1)); echo "=== [$i] $line"
  log=$base.line$i.log
  setsid bash -c "cd '$fakehome' && HOME='$fakehome' $line" > "$log" 2>&1 < /dev/null &
  L=$!
  sleep 14
  echo "nodes: $(timeout 8 ros2 node list 2>/dev/null | tr '\n' ' ')"
  kill -INT -- -$L 2>/dev/null; sleep 5; kill -9 -- -$L 2>/dev/null
  echo "launch errors (unknown arg / exceptions):"; grep -E "Traceback|not a valid|Unknown|InvalidLaunchArgument|Caught exception|process has died" "$log" | head -8
  echo "last exception lines:"; grep -E "^\[[a-z_]+-[0-9]+\] [A-Za-z.]*(Error|Exception):" "$log" | sort -u | head -5
  sleep 2
done < "$base.lines"
