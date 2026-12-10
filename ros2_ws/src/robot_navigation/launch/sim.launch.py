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
    args.append(DeclareLaunchArgument('native_pacer',default_value='false'))
    args += [DeclareLaunchArgument('safety_reflex',default_value='false',description='base_node LiDAR safety reflex on the sim base (robot_hardware.safety)'),DeclareLaunchArgument('safety_creep_mps',default_value='0.0',description='base_node safety_creep_mps (Event 4 car: 0.10)')]
    args += [DeclareLaunchArgument('drive_model_speed',default_value='false',description='base_node DriveModel speed path on the sim base (15 % throttle floor)'),DeclareLaunchArgument('drive_setup_file',default_value='',description='johnny/config/drive_setup.json (needed with drive_model_speed)'),DeclareLaunchArgument('allow_crab',default_value='false',description='base_node allow_crab: cmd_vel linear.y -> same-phase (crab) steering on the sim base')]
    args.append(DeclareLaunchArgument('race_lane_truth',default_value='false',description='Explicit oracle lane source for race scenes; disable when the real image detector publishes /race/lane'))
    args += [DeclareLaunchArgument('surface',default_value='grass'),DeclareLaunchArgument('steering_center_to_lock_s',default_value='0.0',description='Fallback only if shared J6 is null; zero requires a measurement'),DeclareLaunchArgument('drift_deg_per_5m',default_value='19.0'),DeclareLaunchArgument('imu_heading_mode',default_value='gyro_only')]
    description=Path(get_package_share_directory('robot_description'))/'launch/description.launch.py'
    return LaunchDescription(args+[OpaqueFunction(function=check_target),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(description)),launch_arguments={name:LaunchConfiguration(name) for name in names+['calibration_file']}.items()),
        Node(package='robot_navigation',executable='coppelia_bridge',output='screen',parameters=[{'use_sim_time':True,
            'sim_host':LaunchConfiguration('sim_host'),'sim_port':ParameterValue(LaunchConfiguration('sim_port'),value_type=int),
            'geometry_file':LaunchConfiguration('geometry_file'),'lidar_mount_file':LaunchConfiguration('lidar_mount_file'),'calibration_file':LaunchConfiguration('calibration_file'),
            'truth_localization':ParameterValue(LaunchConfiguration('truth_localization'),value_type=bool),
            'native_pacer':ParameterValue(LaunchConfiguration('native_pacer'),value_type=bool),
            'race_lane_truth':ParameterValue(LaunchConfiguration('race_lane_truth'),value_type=bool),
            'surface':LaunchConfiguration('surface'),'imu_heading_mode':LaunchConfiguration('imu_heading_mode'),
            'steering_center_to_lock_s':ParameterValue(LaunchConfiguration('steering_center_to_lock_s'),value_type=float),
            'drift_deg_per_5m':ParameterValue(LaunchConfiguration('drift_deg_per_5m'),value_type=float),
            'camera_hz':ParameterValue(LaunchConfiguration('camera_hz'),value_type=float),
            'safety_reflex':ParameterValue(LaunchConfiguration('safety_reflex'),value_type=bool),
            'safety_creep_mps':ParameterValue(LaunchConfiguration('safety_creep_mps'),value_type=float),
            'drive_model_speed':ParameterValue(LaunchConfiguration('drive_model_speed'),value_type=bool),
            'drive_setup_file':LaunchConfiguration('drive_setup_file'),
            'allow_crab':ParameterValue(LaunchConfiguration('allow_crab'),value_type=bool)}])])
