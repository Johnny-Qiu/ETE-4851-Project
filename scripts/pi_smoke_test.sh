#!/usr/bin/env bash
# Pi-only, no sudo/install/hardware nodes/goals/velocity publication.
set -uo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
log_dir="${AGV_SMOKE_LOG_DIR:-$repo/ros2_ws/log/pi_smoke_$(date +%Y%m%d_%H%M%S)_$$}"
mkdir -p -- "$log_dir" || exit 1
log_dir="$(cd -- "$log_dir" && pwd)"
exec > >(tee -a "$log_dir/summary.log") 2>&1
failed=0
step() {
  local label="$1" file="$2"; shift 2
  if "$@" >"$log_dir/$file" 2>&1; then
    printf 'PASS %-25s %s\n' "$label" "$log_dir/$file"
  else
    local status=$?
    printf 'FAIL %-25s %s (exit %s)\n' "$label" "$log_dir/$file" "$status"
    tail -n 12 "$log_dir/$file"
    failed=1
    return 1
  fi
}
finish() { local exit_status=$?; if ((exit_status != 0)); then failed=1; fi; printf '%s Pi smoke test; logs: %s\n' "$([[ "$failed" == 0 ]] && echo PASS || echo FAIL)" "$log_dir"; }
trap finish EXIT
if [[ ! -r /opt/ros/lyrical/setup.bash ]]; then
  echo "FAIL environment: /opt/ros/lyrical/setup.bash missing; logs: $log_dir"
  failed=1; exit 1
fi
set +u
if ! source /opt/ros/lyrical/setup.bash; then failed=1; exit 1; fi
set -u
# A private loopback domain; all nodes are additionally namespaced and inactive.
export ROS_DOMAIN_ID="$((100 + $$ % 100))"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOCALHOST_ONLY=1
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS2CLI_NO_DAEMON=1
export ROS_LOG_DIR="$log_dir/ros"
geometry="${AGV_GEOMETRY_FILE:-$repo/johnny/config/robot_geometry.json}"
cad="$repo/ros2_ws/src/robot_description/meshes/cad_manifest.json"
if ! step environment environment.log bash -c '
  set -eu
  . /etc/os-release
  printf "Ubuntu=%s codename=%s arch=%s ROS=%s\n" "$VERSION_ID" "$VERSION_CODENAME" "$(dpkg --print-architecture)" "$ROS_DISTRO"
  test "$ID" = ubuntu && test "$VERSION_ID" = 26.04 && test "$VERSION_CODENAME" = resolute
  test "$(dpkg --print-architecture)" = arm64 && test "$ROS_DISTRO" = lyrical
  command -v python3
'; then exit 1; fi
# Use source modules for version discovery before the overlay is built.

if ! step dpkg_versions installed-packages.log dpkg-query -W '-f=${Package}\t${Version}\n' ros-lyrical-nav2-bringup ros-lyrical-nav2-mppi-controller; then exit 1; fi
cat "$log_dir/installed-packages.log"
if ! step nav2_1.5.2_versions versions.log env PYTHONPATH="$repo/ros2_ws/src/robot_navigation:$repo/ros2_ws/src/robot_description:${PYTHONPATH:-}" python3 -m robot_navigation.pi_smoke versions; then exit 1; fi
cat "$log_dir/versions.log"
if ! step colcon_build build.log bash -c '
  set -eu
  cd -- "$1/ros2_ws"
  timeout --signal=INT --kill-after=10s 600s colcon --log-base "$2/colcon" build \
    --build-base "$2/build" --install-base "$2/install" \
    --packages-select robot_description robot_navigation --event-handlers console_direct+
' agv-build "$repo" "$log_dir"; then exit 1; fi
set +u
if ! source "$log_dir/install/setup.bash"; then failed=1; exit 1; fi
set -u
# Verify the installed overlay as well, not merely imports from the source tree.
set +u
source /opt/ros/lyrical/setup.bash
source "$log_dir/install/setup.bash"
set -u
if ! step yaml_parameter_audit parameters.log python3 -m robot_navigation.pi_smoke audit \
  --config-dir "$repo/ros2_ws/src/robot_navigation/config" --geometry "$geometry" --cad "$cad" --output "$log_dir"; then exit 1; fi
if ! step headless_20_seconds bringup-check.log timeout --signal=INT --kill-after=8s 40s \
  python3 -m robot_navigation.pi_smoke runtime --output "$log_dir" --seconds 20; then exit 1; fi
echo 'MPPI gate stays ON: controllers/planner remain unconfigured, no goals or motor commands are sent.'
echo 'PASS means build/schema/startup checks only; it is not autonomous-driving acceptance.'
exit "$failed"