"""J9 on the real car: navigation only (no game logic), so goals can be sent by hand with
johnny/diagnostics/goal_test.py. Start car.launch.py first (base node + EKF) with the car on its start pose.

    ros2 launch robot_bringup nav_car.launch.py                      # simple goal follower (default)
    ros2 launch robot_bringup nav_car.launch.py controller:=mppi     # full Nav2: Smac planner + MPPI + BT

map -> odom is static at the start pose (start_x/start_y/start_yaw, field frame), like game_car.launch.py. Both
controllers publish /cmd_vel directly here (game_control false); nothing here arms the car (goal_test.py does).
block_layout:=ccw|cw tells the simple follower where the Event 3 cinder blocks are.
mppi_profile:=tuned (default, 1500 samples x 60 steps) | light (800 x 45) | heavy (2500 x 60): MPPI work per cycle,
for the J27 loop-rate test on the Pi (must hold 25 Hz).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

REPO = os.path.expanduser('~/ETE-4851-Project')


def generate_launch_description():
    nav = os.path.join(get_package_share_directory('robot_navigation'), 'launch', 'nav2_initial.launch.py')
    args = [DeclareLaunchArgument(n, default_value=d) for n, d in (
        ('start_x', '0.0'), ('start_y', '0.0'), ('start_yaw', '0.0'), ('controller', 'simple'),
        ('block_layout', ''), ('max_speed', '0.8'), ('surface', 'grass'), ('mppi_profile', 'tuned'),
        ('geometry_file', os.path.join(REPO, 'johnny/config/robot_geometry.json')),
        ('map_file', os.path.join(REPO, 'simulation/coppeliasim/maps/events34_geofence.yaml')))]
    L = LaunchConfiguration
    cfg = os.path.join(get_package_share_directory('robot_navigation'), 'config')
    tuning = PythonExpression(["'" + cfg + "/mppi_tuned.json' if '", L('mppi_profile'), "' == 'tuned' else '" + cfg +
                               "/mppi_pi_' + '", L('mppi_profile'), "' + '.json'"])
    return LaunchDescription(args + [
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom_start_pose',
             arguments=['--x', L('start_x'), '--y', L('start_y'), '--yaw', L('start_yaw'),
                        '--frame-id', 'map', '--child-frame-id', 'odom']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav), launch_arguments={
            'geometry_file': L('geometry_file'), 'map_file': L('map_file'), 'surface': L('surface'),
            'tuning_file': tuning, 'controller': L('controller'), 'block_layout': L('block_layout'), 'max_speed': L('max_speed'),
            'game_control': 'false', 'use_sim_time': 'false'}.items()),
    ])
