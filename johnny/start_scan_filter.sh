#!/bin/bash
# LiDAR grass-dot filter: /scan -> /scan_filtered (robot_perception scan_filter_node, 2026-12-11).
# Started by start_all.sh (skip with NO_SCAN_FILTER=1). Tune live: ros2 param set /scan_filter <name> <value>
source /opt/ros/lyrical/setup.bash
source "$(dirname "$0")/../ros2_ws/install/setup.bash"
exec ros2 run robot_perception scan_filter_node
