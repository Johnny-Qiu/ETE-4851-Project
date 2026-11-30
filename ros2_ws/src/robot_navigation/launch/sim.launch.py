import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def check_target(context):
    if os.environ.get('ROS_DISTRO')!='lyrical':raise RuntimeError('Source /opt/ros/lyrical/setup.bash; this launch targets the confirmed Pi Lyrical distribution')
    return []


def generate_launch_description():
    names=['geometry_file','lidar_mount_file'];args=[DeclareLaunchArgument(name) for name in names]
    args.append(DeclareLaunchArgument('calibration_file',default_value=str(Path.home()/'robot_nav_calibration.json')))
    args += [DeclareLaunchArgument('sim_host',default_value='127.0.0.1'),DeclareLaunchArgument('sim_port',default_value='23000'),DeclareLaunchArgument('truth_localization',default_value='false'),DeclareLaunchArgument('camera_hz',default_value='30.0')]
    description=Path(get_package_share_directory('robot_description'))/'launch/description.launch.py'
    return LaunchDescription(args+[OpaqueFunction(function=check_target),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(description)),launch_arguments={name:LaunchConfiguration(name) for name in names+['calibration_file']}.items()),
        Node(package='robot_navigation',executable='coppelia_bridge',output='screen',parameters=[{'use_sim_time':True,
            'sim_host':LaunchConfiguration('sim_host'),'sim_port':ParameterValue(LaunchConfiguration('sim_port'),value_type=int),
            'geometry_file':LaunchConfiguration('geometry_file'),'lidar_mount_file':LaunchConfiguration('lidar_mount_file'),'calibration_file':LaunchConfiguration('calibration_file'),
            'truth_localization':ParameterValue(LaunchConfiguration('truth_localization'),value_type=bool),
            'camera_hz':ParameterValue(LaunchConfiguration('camera_hz'),value_type=float)}])])
