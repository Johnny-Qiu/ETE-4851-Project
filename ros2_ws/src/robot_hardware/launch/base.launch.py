"""Real-car base: base_node + static base_link -> imu_link (IMU axes remapped in FW9, so identity).
The base_link -> laser TF comes from johnny/start_lidar_tf.sh (already started by start_all.sh).

    ros2 launch robot_hardware base.launch.py surface:=grass heading_hold:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [DeclareLaunchArgument('surface', default_value='pavement'),
            DeclareLaunchArgument('safety', default_value='true'),
             DeclareLaunchArgument('heading_hold', default_value='false'),
             DeclareLaunchArgument('heading_hold_blend', default_value='false'),
             DeclareLaunchArgument('heading_hold_keep_target', default_value='false')]
    base = Node(package='robot_hardware', executable='base_node', output='screen',
                parameters=[{'surface': LaunchConfiguration('surface'),
                             'safety': LaunchConfiguration('safety'),
                             'heading_hold': LaunchConfiguration('heading_hold'),
                             'heading_hold_blend': LaunchConfiguration('heading_hold_blend'),
                             'heading_hold_keep_target': LaunchConfiguration('heading_hold_keep_target')}])
    imu_tf = Node(package='tf2_ros', executable='static_transform_publisher',
                  arguments=['--frame-id', 'base_link', '--child-frame-id', 'imu_link'])
    return LaunchDescription(args + [base, imu_tf])
