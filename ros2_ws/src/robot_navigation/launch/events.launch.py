"""Game command authority; run alongside base/localization or sim.launch.py.

The map paths are deliberately required: the exit map must omit the geofence.
No referee start is synthesized by this launch.
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share=Path(get_package_share_directory('robot_navigation'))
    args=[DeclareLaunchArgument('geometry_file'),DeclareLaunchArgument('geofence_map_file'),
          DeclareLaunchArgument('exit_map_file'),DeclareLaunchArgument('role',default_value='evader'),
          DeclareLaunchArgument('surface',default_value='grass'),DeclareLaunchArgument('tuning_file',default_value=str(share/'config/mppi_tuned.json')),
          DeclareLaunchArgument('use_sim_time',default_value='true'),DeclareLaunchArgument('forward_only',default_value='false'),
          DeclareLaunchArgument('align_deployment',default_value='true'),
          DeclareLaunchArgument('trader_block_layout',default_value='')]
    return LaunchDescription(args+[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/nav2_initial.launch.py')),
                                 launch_arguments={'geometry_file':LaunchConfiguration('geometry_file'),
                                                   'map_file':LaunchConfiguration('geofence_map_file'),
                                                   'surface':LaunchConfiguration('surface'),
                                                   'tuning_file':LaunchConfiguration('tuning_file'),
                                                   'game_control':'true','event_role':LaunchConfiguration('role'),'use_sim_time':LaunchConfiguration('use_sim_time'),
                                                   'forward_only':LaunchConfiguration('forward_only')}.items()),
        Node(package='robot_navigation',executable='event_runner',output='screen',parameters=[{
            'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool),'role':LaunchConfiguration('role'),
            'geometry_file':LaunchConfiguration('geometry_file'),
            'forward_only':ParameterValue(LaunchConfiguration('forward_only'),value_type=bool),
            'align_deployment':ParameterValue(LaunchConfiguration('align_deployment'),value_type=bool),
            'posts_file':str(share/'config/event_posts.json'),
            'trader_block_layout':LaunchConfiguration('trader_block_layout'),
            'geofence_map_file':LaunchConfiguration('geofence_map_file'),
            'exit_map_file':LaunchConfiguration('exit_map_file')}])])
