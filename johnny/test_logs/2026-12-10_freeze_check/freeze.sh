#!/usr/bin/env bash
# Freeze check (2026-12-10 evening): colcon test of the 4 packages + headless launch of every FRIDAY_CARD.md line,
# on a clean archive of origin/johnny/dev in ./src. Own install base, own ROS domain, own PIDs only.
set -o pipefail
source /opt/agv-lyrical/environment.bash
here=$(cd "$(dirname "$0")" && pwd); repo=$here/src; base=/opt/agv-lyrical/freeze-check
rm -rf "$base"; mkdir -p "$base"
cd "$repo/ros2_ws"
echo "### build"
colcon --log-base "$base/colcon-log" build --build-base "$base/build" --install-base "$base/install" \
  --symlink-install --event-handlers console_cohesion+ > "$base/build.log" 2>&1 && echo "build OK" || { echo "BUILD FAILED"; tail -30 "$base/build.log"; }
source "$base/install/setup.bash"
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1
echo "### colcon test"
colcon --log-base "$base/colcon-log" test --build-base "$base/build" --install-base "$base/install" \
  --packages-select robot_navigation robot_hardware robot_bringup robot_perception --event-handlers console_cohesion+ \
  > "$base/test.log" 2>&1; echo "colcon test rc=$?"
colcon test-result --test-result-base "$base/build" --verbose 2>&1 | tail -60
for p in robot_navigation robot_hardware robot_bringup robot_perception; do
  echo "--- $p: $(grep -hoE '[0-9]+ (passed|failed|skipped|error|errors)[^=]*' "$base/build/$p/pytest.xml" "$base/test.log" 2>/dev/null | head -0)"
  grep -E "^(FAILED|ERROR) |[0-9]+ passed|[0-9]+ failed" "$base/build/$p/colcon_test.rc" 2>/dev/null
done
grep -E "=+ .*(passed|failed|error).* =+$" "$base/test.log" | sed 's/=//g'
grep -E "^(FAILED|ERROR) " "$base/test.log" | sort -u | head -40
echo "### card launch"
fakehome=$base/home; mkdir -p "$fakehome"; ln -sfn "$repo" "$fakehome/ETE-4851-Project"
grep -E '^([A-Z_]+=[^ ]+ )*ros2 launch ' "$repo/docs/FRIDAY_CARD.md" | tr -d $'\r' | sed 's/ *$//' > "$base/lines"
i=0
while IFS= read -r line; do
  i=$((i+1)); echo "=== [$i] $line"
  log=$base/line$i.log
  setsid bash -c "cd '$fakehome' && HOME='$fakehome' $line" > "$log" 2>&1 < /dev/null &
  L=$!
  sleep 14
  echo "nodes: $(timeout 8 ros2 node list 2>/dev/null | tr '\n' ' ')"
  kill -INT -- -$L 2>/dev/null; sleep 5; kill -9 -- -$L 2>/dev/null
  grep -E 'process has died|Caught exception in launch|InvalidLaunchArgument|not a valid|[A-Za-z]+(Error|Exception):' "$log" \
    | grep -v 'ExternalShutdown\|KeyboardInterrupt\|transition 13' | sed -E 's/\[[0-9.]+\]//g; s/pid [0-9]+, //; s/cmd .*//' | sort -u | head -6
  sleep 2
done < "$base/lines"
echo "### done"
