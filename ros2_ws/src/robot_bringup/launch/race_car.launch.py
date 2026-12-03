"""Event 2 on the real car: base_node (LiDAR safety OFF) + lane_node + Codex's race_runner. No EKF, no Nav2.

Cameras come from johnny/start_all.sh (NO_DASHBOARD=1 so the serial port is free; NO_LIDAR=1 is fine).
Arm + start + log with johnny/race/race_go.py; nothing here arms the car or starts the race.

    ros2 launch robot_bringup race_car.launch.py course_length_m:=28.84 speed_fraction:=0.25

course_length_m = start-line plane to turnaround-tape plane, along the lane (19 tiles x ~59.75 in = 28.84 m).
LiDAR safety is off on purpose: its reverse cap is 0.4 m/s and the slope ahead reads as an obstacle. Someone must
hold the disarm (Ctrl+C in race_go.py) for every run.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

REPO = os.path.expanduser('~/ETE-4851-Project')


def generate_launch_description():
    share = get_package_share_directory
    cfg = LaunchConfiguration('config_dir')
    args = [DeclareLaunchArgument(n, default_value=d) for n, d in (
        ('course_length_m', ''), ('speed_fraction', '0.25'), ('surface', 'pavement'), ('start_edge_gap_m', '0.0'),
        ('debug', 'true'), ('config_dir', os.path.join(REPO, 'johnny/config')),
        ('camera_mounts_file', os.path.join(REPO, 'simulation/coppeliasim/config/camera_mounts.json')))]
    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('robot_hardware'), 'launch', 'base.launch.py')),
        launch_arguments={'surface': LaunchConfiguration('surface'), 'safety': 'false',
                          'heading_hold': 'false'}.items())
    lane = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('robot_perception'), 'launch', 'lane.launch.py')),
        launch_arguments={'debug': LaunchConfiguration('debug')}.items())
    race = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('robot_navigation'), 'launch', 'race.launch.py')),
        launch_arguments={
            'geometry_file': PathJoinSubstitution([cfg, 'robot_geometry.json']),
            'camera_geometry_file': PathJoinSubstitution([cfg, 'camera_geometry.json']),
            'camera_mounts_file': LaunchConfiguration('camera_mounts_file'),
            'course_length_m': LaunchConfiguration('course_length_m'),
            'start_edge_gap_m': LaunchConfiguration('start_edge_gap_m'),
            'speed_fraction': LaunchConfiguration('speed_fraction'),
            'surface': LaunchConfiguration('surface')}.items())
    return LaunchDescription(args + [base, lane, race])
