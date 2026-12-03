"""Event 2 lane detector. Needs the cameras (johnny/cameras/start_cameras_wide.sh).
    ros2 launch robot_perception lane.launch.py debug:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [DeclareLaunchArgument('debug', default_value='false'),
            DeclareLaunchArgument('tile_seams', default_value='false')]
    return LaunchDescription(args + [Node(
        package='robot_perception', executable='lane_node', output='screen',
        parameters=[{'debug': ParameterValue(LaunchConfiguration('debug'), value_type=bool),
                     'tile_seams': ParameterValue(LaunchConfiguration('tile_seams'), value_type=bool)}])])
