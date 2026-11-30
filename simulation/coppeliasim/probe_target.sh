#!/usr/bin/env bash
# Read-only target facts. Run on the Pi or the desktop AFTER it is set up.
set -euo pipefail
if [[ ! -f /opt/ros/lyrical/setup.bash ]]; then
  echo 'Confirmed target is ROS 2 Lyrical at /opt/ros/lyrical; this host is not ready.' >&2
  exit 2
fi
set +u
source /opt/ros/lyrical/setup.bash
set -u
cat /etc/os-release
printf 'ROS_DISTRO=%s\nRMW_IMPLEMENTATION=%s\nROS_DOMAIN_ID=%s\n' "$ROS_DISTRO" "${RMW_IMPLEMENTATION:-default}" "${ROS_DOMAIN_ID:-default}"
dpkg-query -W ros-lyrical-nav2-mppi-controller ros-lyrical-navigation2 || true
ros2 pkg prefix nav2_mppi_controller
# No ROS installation, network changes, tuning, or hardware commands are made.
