"""Real car: base_node (+ base_link -> imu_link TF) and the EKF. Sensors (LiDAR, laser TF, cameras) come from
johnny/start_all.sh; stop the drive dashboard first (base_node needs the serial port).

    ros2 launch robot_bringup car.launch.py surface:=grass
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    hw = os.path.join(get_package_share_directory('robot_hardware'), 'launch', 'base.launch.py')
    here = os.path.join(get_package_share_directory('robot_bringup'), 'launch', 'ekf.launch.py')
    args = [DeclareLaunchArgument(n, default_value=d) for n, d in
            (('surface', 'pavement'), ('safety', 'true'), ('heading_hold', 'false'))]
    base = IncludeLaunchDescription(PythonLaunchDescriptionSource(hw), launch_arguments={
        n: LaunchConfiguration(n) for n in ('surface', 'safety', 'heading_hold')}.items())
    return LaunchDescription(args + [base, IncludeLaunchDescription(PythonLaunchDescriptionSource(here))])
