"""Real car: base_node (+ base_link -> imu_link TF) and the EKF. Sensors (LiDAR, laser TF, cameras) come from
johnny/start_all.sh; stop the drive dashboard first (base_node needs the serial port).

    ros2 launch robot_bringup car.launch.py surface:=grass
    ros2 launch robot_bringup car.launch.py surface:=grass safety_creep_mps:=0.10     # Event 4 (Trader docking)
    ros2 launch robot_bringup car.launch.py surface:=grass allow_crab:=true          # crab test (crab_test.py)
    ros2 launch robot_bringup car.launch.py surface:=grass allow_crab:=true crab_hold_kp:=3.0   # J40c: heading-hold gain (default 2.0)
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
            (('surface', 'pavement'), ('safety', 'true'), ('heading_hold', 'false'), ('safety_creep_mps', '0.0'),
             ('allow_crab', 'false'), ('crab_hold_kp', '2.0'), ('crab_hold_max', '0.6'))]
    base = IncludeLaunchDescription(PythonLaunchDescriptionSource(hw), launch_arguments={
        n: LaunchConfiguration(n) for n in ('surface', 'safety', 'heading_hold', 'safety_creep_mps', 'allow_crab', 'crab_hold_kp',
                                         'crab_hold_max')}.items())
    return LaunchDescription(args + [base, IncludeLaunchDescription(PythonLaunchDescriptionSource(here))])
