"""Run the normal simulated bridge with its command input isolated for Event 4.

isolate_status (2026-12-10, E4N_DRIVE_STATUS=1, default false): also move the plant's /drive/status (a bare reason
string) to /simulation/e4n/plant_status, so event_match can publish base_node-shaped /drive/status JSON from the
Event4Base reflex (safety_stop, clear_ahead), as the car's base_node does. game_core blocked_for and goal_follower read it."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    bridge = Path(get_package_share_directory('robot_navigation')) / 'launch/sim.launch.py'
    arguments = ('geometry_file', 'lidar_mount_file', 'sim_host', 'sim_port', 'native_pacer',
                 'truth_localization', 'surface')
    def group(isolate):
        remaps = [SetRemap(src='/cmd_vel', dst='/simulation/e4n/applied_cmd_vel')]
        if isolate:
            remaps.append(SetRemap(src='/drive/status', dst='/simulation/e4n/plant_status'))
        condition = (IfCondition if isolate else UnlessCondition)(LaunchConfiguration('isolate_status'))
        return GroupAction(remaps + [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bridge)),
                                     launch_arguments={name: LaunchConfiguration(name) for name in arguments}.items()),
        ], condition=condition)
    return LaunchDescription([DeclareLaunchArgument(name) for name in arguments]
                             + [DeclareLaunchArgument('isolate_status', default_value='false'), group(False), group(True)])
