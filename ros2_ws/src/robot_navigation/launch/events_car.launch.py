"""Wall-clock Nav2 (or the simple goal follower) + event_runner only; no simulator, arming or synthetic start.

Real car (2026-12-08): controller defaults to simple (goal_follower); controller:=mppi for full Nav2. Paths default to
the repo checkout at ~/ETE-4851-Project, as race_car.launch.py does.

    ros2 launch robot_navigation events_car.launch.py role:=hunter
    ros2 launch robot_navigation events_car.launch.py role:=evader block_layout:=ccw evader_profile:=typical
    ros2 launch robot_navigation events_car.launch.py role:=trader trader_block_layout:=proposal   # blocks known to the
                                                     # Trader (config/event4_blocks.json); '' (default) = none known
    TRADER_MIN_REQUEST=0.25 ros2 launch robot_navigation events_car.launch.py role:=trader   # only if 15 % throttle
                                                                     # stalls on grass (DOCK asks 0.08 m/s; trader.py)
    ros2 launch robot_navigation events_car.launch.py role:=trader trader_crab_dodge:=true   # Friday crab dodge
                                                     # (2026-12-10); car.launch.py allow_crab:=true on the base
"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

REPO = os.path.expanduser('~/ETE-4851-Project')


def generate_launch_description():
    share=Path(get_package_share_directory('robot_navigation'))
    maps=os.path.join(REPO,'simulation/coppeliasim/maps')
    defaults={'geometry_file':os.path.join(REPO,'johnny/config/robot_geometry.json'),
              'geofence_map_file':os.path.join(maps,'events34_geofence.yaml'),
              'exit_map_file':os.path.join(maps,'events34.yaml'),
              'role':'evader','surface':'grass','tuning_file':str(share/'config/mppi_tuned.json'),
              'controller':'simple','block_layout':'','max_speed':'1.0','event_params_file':'','evader_profile':'',
              'blocked_detour_s':'0.0','evader_deploy_speed':'0.0','evader_flee_away_deg':'0.0','evader_flee_rollout':'0.0','trader_block_layout':'','trader_crab_dodge':'false'}
    args={name:LaunchConfiguration(name) for name in defaults}
    args['use_sim_time']='false'
    return LaunchDescription([DeclareLaunchArgument(name,default_value=value) for name,value in defaults.items()]+
        [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/events.launch.py')),launch_arguments=args.items())])
