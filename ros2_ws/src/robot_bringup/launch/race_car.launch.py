"""Event 2 on the real car: base_node (LiDAR safety OFF) + lane_node + Codex's race_runner. No EKF, no Nav2.

Cameras come from johnny/start_all.sh (NO_DASHBOARD=1 so the serial port is free; NO_LIDAR=1 is fine).
Arm + start + log with johnny/race/race_go.py; nothing here arms the car or starts the race.

    ros2 launch robot_bringup race_car.launch.py course_length_m:=28.96 speed_fraction:=0.5 heading_fallback:=true tile_seams:=true target_overshoot_m:=0.4

lane_filter:=true (2026-12-08): steer to the lane centre from wheels + IMU + both cameras (LaneRace). It runs the
heading-fallback race logic and turns the base heading hold OFF (the hold would fight the lane steering).

course_length_m = start-line plane to turnaround-tape plane, along the lane (19 tiles x ~59.75 in = 28.84 m).
LiDAR safety is off on purpose: its reverse cap is 0.4 m/s and the slope ahead reads as an obstacle. Someone must
hold the disarm (Ctrl+C in race_go.py) for every run.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression

REPO = os.path.expanduser('~/ETE-4851-Project')


def generate_launch_description():
    share = get_package_share_directory
    cfg = LaunchConfiguration('config_dir')
    fallback = LaunchConfiguration('heading_fallback')
    lane_filter = LaunchConfiguration('lane_filter')
    on = lambda value: ["'", value, "'.lower() in ('true', '1')"]
    # Base hold only in the default heading-fallback mode; race logic in either mode.
    base_hold = PythonExpression(on(fallback) + [' and not '] + on(lane_filter))
    race_fallback = PythonExpression(on(fallback) + [' or '] + on(lane_filter))
    args = [DeclareLaunchArgument(n, default_value=d) for n, d in (
        ('course_length_m', ''), ('speed_fraction', '0.25'), ('surface', 'pavement'), ('start_edge_gap_m', '0.0'),
        ('heading_fallback', 'false'), ('lane_filter', 'false'), ('tile_seams', 'false'), ('use_confirmed_tape', 'false'),
        ('target_overshoot_m', '0.20'), ('race_timeout_s', '120.0'), ('lane_lookahead_per_mps', '1.4'),
        ('finish_odom_extension_m', '0.0'), ('filter_rear_lane_jumps', 'false'),
        ('race_steer_mode', '4ws'), ('lane_rear_uphill', 'true'),
        ('debug', 'true'), ('config_dir', os.path.join(REPO, 'johnny/config')),
        ('camera_mounts_file', os.path.join(REPO, 'simulation/coppeliasim/config/camera_mounts.json')))]
    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('robot_hardware'), 'launch', 'base.launch.py')),
        launch_arguments={'surface': LaunchConfiguration('surface'), 'safety': 'false',
                          'heading_hold': base_hold, 'heading_hold_blend': base_hold,
                          'heading_hold_keep_target': base_hold}.items())
    lane = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('robot_perception'), 'launch', 'lane.launch.py')),
        launch_arguments={'debug': LaunchConfiguration('debug'),
                          'tile_seams': LaunchConfiguration('tile_seams')}.items())
    race = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('robot_navigation'), 'launch', 'race.launch.py')),
        launch_arguments={
            'geometry_file': PathJoinSubstitution([cfg, 'robot_geometry.json']),
            'camera_geometry_file': PathJoinSubstitution([cfg, 'camera_geometry.json']),
            'camera_mounts_file': LaunchConfiguration('camera_mounts_file'),
            'course_length_m': LaunchConfiguration('course_length_m'),
            'start_edge_gap_m': LaunchConfiguration('start_edge_gap_m'),
            'speed_fraction': LaunchConfiguration('speed_fraction'),
            'heading_fallback': race_fallback,
            'lane_filter': lane_filter,
            'lane_lookahead_per_mps': LaunchConfiguration('lane_lookahead_per_mps'),
            # Declared + forwarded 2026-12-08: before this, these two given on the command line never reached
            # race_runner (it ran with 0.0 / false). Defaults unchanged.
            'finish_odom_extension_m': LaunchConfiguration('finish_odom_extension_m'),
            'filter_rear_lane_jumps': LaunchConfiguration('filter_rear_lane_jumps'),
            # 2026-12-11: single = front axle uphill / rear on the return; false = rear camera ignored uphill.
            'race_steer_mode': LaunchConfiguration('race_steer_mode'),
            'lane_rear_uphill': LaunchConfiguration('lane_rear_uphill'),
            'target_overshoot_m': LaunchConfiguration('target_overshoot_m'),
            'race_timeout_s': LaunchConfiguration('race_timeout_s'),
            'use_confirmed_tape': LaunchConfiguration('use_confirmed_tape'),
            'surface': LaunchConfiguration('surface')}.items())
    return LaunchDescription(args + [base, lane, race])
