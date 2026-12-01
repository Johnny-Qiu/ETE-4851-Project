"""EKF (robot_localization) with config/ekf.yaml -> /odometry/filtered and TF odom -> base_link."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('robot_bringup'), 'config', 'ekf.yaml')
    return LaunchDescription([Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                                   output='screen', parameters=[cfg])])
