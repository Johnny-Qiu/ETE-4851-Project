import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_description.geometry import load_geometry,load_mount
from robot_description.description import generate


def start(context):
    get=lambda name:LaunchConfiguration(name).perform(context)
    share=Path(get_package_share_directory('robot_description'))
    urdf=generate(load_geometry(get('geometry_file')),load_mount(get('lidar_mount_file'),get('calibration_file')),json.loads((share/'meshes/cad_manifest.json').read_text()))
    return [Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':urdf,'use_sim_time':get('use_sim_time').lower()=='true'}])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('geometry_file',description='Absolute path to authoritative config/robot_geometry.json (or johnny/config layout)'),
        DeclareLaunchArgument('lidar_mount_file',description='Absolute path to shared lidar_mount.json'),
        DeclareLaunchArgument('calibration_file',default_value=str(Path.home()/'robot_nav_calibration.json')),
        DeclareLaunchArgument('use_sim_time',default_value='true'),OpaqueFunction(function=start)])
