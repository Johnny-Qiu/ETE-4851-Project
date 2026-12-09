"""Run the normal simulated bridge with its command input isolated for Event 4."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    bridge = Path(get_package_share_directory('robot_navigation')) / 'launch/sim.launch.py'
    arguments = ('geometry_file', 'lidar_mount_file', 'sim_host', 'sim_port', 'native_pacer',
                 'truth_localization', 'surface')
    return LaunchDescription([DeclareLaunchArgument(name) for name in arguments] + [GroupAction([
        SetRemap(src='/cmd_vel', dst='/simulation/e4n/applied_cmd_vel'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bridge)),
                                 launch_arguments={name: LaunchConfiguration(name) for name in arguments}.items()),
    ])])
