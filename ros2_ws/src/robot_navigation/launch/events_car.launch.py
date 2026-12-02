"""Wall-clock Nav2 + event_runner only; no simulator, arming or synthetic start."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share=Path(get_package_share_directory('robot_navigation'))
    required=['geometry_file','geofence_map_file','exit_map_file']
    defaults={'role':'evader','surface':'grass','tuning_file':str(share/'config/mppi_tuned.json')}
    args={name:LaunchConfiguration(name) for name in required+list(defaults)}
    args['use_sim_time']='false'
    return LaunchDescription([DeclareLaunchArgument(name) for name in required]+
        [DeclareLaunchArgument(name,default_value=value) for name,value in defaults.items()]+
        [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/events.launch.py')),launch_arguments=args.items())])
