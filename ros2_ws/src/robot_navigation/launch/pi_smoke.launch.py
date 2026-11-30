"""Inactive, headless Nav2 process smoke test. No lifecycle manager or hardware."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    namespace=LaunchConfiguration('namespace')
    params=LaunchConfiguration('params_file')
    nodes=[]
    for name,package in [('map_server','nav2_map_server'),('controller_server','nav2_controller'),('planner_server','nav2_planner')]:
        nodes.append(Node(package=package,executable=name,name=name,namespace=namespace,
            output='screen',parameters=[params,{'autostart_node':False,'use_sim_time':False}],
            remappings=[('cmd_vel','smoke_velocity_disabled'),('/cmd_vel','smoke_velocity_disabled'),
                        ('/scan','smoke_scan_unused'),('/odometry/filtered','smoke_odom_unused')]))
    return LaunchDescription([DeclareLaunchArgument('params_file'),DeclareLaunchArgument('namespace')]+nodes)