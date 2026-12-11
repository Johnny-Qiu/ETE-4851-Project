#!/usr/bin/env bash
# Freeze check part 2: colcon test ran setup.py unittest (0 tests); run each package's pytest suite on the freeze build.
source /opt/agv-lyrical/environment.bash
source /opt/agv-lyrical/freeze-check/install/setup.bash
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1
cd "$(dirname "$0")/src"
for p in robot_navigation robot_hardware robot_bringup robot_perception; do
  echo "### $p"
  timeout 1500 python3 -m pytest -q -p no:cacheprovider -o addopts= "ros2_ws/src/$p/test" 2>&1 | grep -E "^(FAILED|ERROR) |passed|failed|error" | tail -25
done
echo "### done"
