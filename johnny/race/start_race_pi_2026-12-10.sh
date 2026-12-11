#!/bin/bash
source /opt/ros/lyrical/setup.bash
source ~/ETE-4851-Project/ros2_ws/install/setup.bash
exec ros2 launch robot_bringup race_car.launch.py course_length_m:=28.08 \
  speed_fraction:=${SPEED:-0.5} heading_fallback:=true tile_seams:=true \
  target_overshoot_m:=0.0 use_confirmed_tape:=false debug:=false \
  finish_odom_extension_m:=0.50 filter_rear_lane_jumps:=true lane_filter:=${LANE:-false} lane_lookahead_per_mps:=${LOOKAHEAD:-1.4}
