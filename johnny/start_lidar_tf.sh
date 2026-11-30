#!/bin/bash
# Static transform base_link (car centre) -> laser, from johnny/config/lidar_mount.json (johnny/dev).
# Lets any ROS node (RViz, SLAM, planners) put LiDAR points relative to the car centre.
# Do not run together with autonomous_testing's explore.launch.py: it publishes its own base_link -> laser.
source /opt/ros/lyrical/setup.bash
ARGS=$(python3 "$(dirname "$0")/lidar_mount.py") || exit 1
echo "base_link -> laser: $ARGS"
exec ros2 run tf2_ros static_transform_publisher $ARGS
