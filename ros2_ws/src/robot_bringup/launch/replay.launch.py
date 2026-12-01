"""Offline EKF check: replay a recording through the EKF (no car needed).
    ros2 launch robot_bringup replay.launch.py file:=$HOME/ETE-4851-Project/johnny/test_logs/2026-11-30_outdoor/j2_distance.csv.gz t0:=1705 t1:=1725
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [DeclareLaunchArgument('file'), DeclareLaunchArgument('t0', default_value='0.0'),
            DeclareLaunchArgument('t1', default_value='1000000000.0')]
    replay = Node(package='robot_bringup', executable='replay_log', output='screen',
                  parameters=[{'file': LaunchConfiguration('file'),
                               't0': LaunchConfiguration('t0'), 't1': LaunchConfiguration('t1')}])
    ekf = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([FindPackageShare('robot_bringup'), 'launch', 'ekf.launch.py'])))
    imu_tf = Node(package='tf2_ros', executable='static_transform_publisher',
                  arguments=['--frame-id', 'base_link', '--child-frame-id', 'imu_link'])
    stop = RegisterEventHandler(OnProcessExit(target_action=replay, on_exit=[Shutdown()]))
    return LaunchDescription(args + [ekf, imu_tf, replay, stop])
