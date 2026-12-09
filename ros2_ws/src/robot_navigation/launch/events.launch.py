"""Game command authority; run alongside base/localization or sim.launch.py.

The map paths are deliberately required: the exit map must omit the geofence.
No referee start is synthesized by this launch.

controller:=mppi (default, Nav2 controller + BT) or simple (robot_navigation goal_follower: match2d's Dubins +
pure-pursuit follower; map_server and planner_server's global costmap still run). block_layout:=ccw|cw gives the
announced Event 3 blocks to the follower and the Evader. event_params_file:=<yaml> adds event_runner parameters
(anything else).
evader_profile:=typical|strong_short|strong_tall picks the Evader's match-day settings bundle (event_node).
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def runner(context):
    share=Path(get_package_share_directory('robot_navigation'))
    get=lambda name:LaunchConfiguration(name).perform(context)
    flag=lambda name:get(name).lower() in ('true','1')
    params=[{'use_sim_time':flag('use_sim_time'),'role':get('role'),
             'geometry_file':get('geometry_file'),
             'forward_only':flag('forward_only'),
             'align_deployment':flag('align_deployment'),
             'controller':get('controller'),
             'posts_file':str(share/'config/event_posts.json'),
             'geofence_map_file':get('geofence_map_file'),
             'exit_map_file':get('exit_map_file')}]
    if get('block_layout'):params[0]['evader_block_layout']=get('block_layout')
    if get('trader_block_layout'):params[0]['trader_block_layout']=get('trader_block_layout')
    if get('evader_profile'):params[0]['evader_profile']=get('evader_profile')
    if get('event_params_file'):params.append(get('event_params_file'))
    return [Node(package='robot_navigation',executable='event_runner',output='screen',parameters=params)]


def generate_launch_description():
    share=Path(get_package_share_directory('robot_navigation'))
    args=[DeclareLaunchArgument('geometry_file'),DeclareLaunchArgument('geofence_map_file'),
          DeclareLaunchArgument('exit_map_file'),DeclareLaunchArgument('role',default_value='evader'),
          DeclareLaunchArgument('surface',default_value='grass'),DeclareLaunchArgument('tuning_file',default_value=str(share/'config/mppi_tuned.json')),
          DeclareLaunchArgument('use_sim_time',default_value='true'),DeclareLaunchArgument('forward_only',default_value='false'),
          DeclareLaunchArgument('align_deployment',default_value='true'),
          DeclareLaunchArgument('controller',default_value='mppi'),DeclareLaunchArgument('block_layout',default_value=''),
          DeclareLaunchArgument('max_speed',default_value='1.0'),DeclareLaunchArgument('event_params_file',default_value=''),
          DeclareLaunchArgument('trader_block_layout',default_value=''),
          DeclareLaunchArgument('evader_profile',default_value='',description='typical | strong_short | strong_tall (Evader match-day bundle)')]
    return LaunchDescription(args+[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/nav2_initial.launch.py')),
                                 launch_arguments={'geometry_file':LaunchConfiguration('geometry_file'),
                                                   'map_file':LaunchConfiguration('geofence_map_file'),
                                                   'surface':LaunchConfiguration('surface'),
                                                   'tuning_file':LaunchConfiguration('tuning_file'),
                                                   'game_control':'true','event_role':LaunchConfiguration('role'),'use_sim_time':LaunchConfiguration('use_sim_time'),
                                                   'forward_only':LaunchConfiguration('forward_only'),
                                                   'controller':LaunchConfiguration('controller'),
                                                   'block_layout':LaunchConfiguration('block_layout'),
                                                   'max_speed':LaunchConfiguration('max_speed')}.items()),
        OpaqueFunction(function=runner)])
