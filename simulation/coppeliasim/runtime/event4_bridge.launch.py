"""Run the normal simulated bridge with its command input isolated for Event 4."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap


def generate_launch_description():
    bridge = Path(get_package_share_directory('robot_navigation')) / 'launch/sim.launch.py'
    return LaunchDescription([GroupAction([
        SetRemap(src='/cmd_vel', dst='/simulation/e4n/applied_cmd_vel'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bridge))),
    ])])
