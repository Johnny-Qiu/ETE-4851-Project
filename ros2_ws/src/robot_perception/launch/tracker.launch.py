"""LiDAR tracker. Needs /scan, the base_link -> laser TF (start_lidar_tf.sh) and odom -> base_link (EKF).
    ros2 launch robot_perception tracker.launch.py frame:=odom
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [DeclareLaunchArgument('frame', default_value='odom'),
            DeclareLaunchArgument('posts_file', default_value='')]
    return LaunchDescription(args + [Node(
        package='robot_perception', executable='tracker_node', output='screen',
        parameters=[{'frame': LaunchConfiguration('frame'), 'posts_file': LaunchConfiguration('posts_file')}])])
