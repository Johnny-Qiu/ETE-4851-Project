"""Standalone race runner. Default wall clock; no base arming or simulator."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    required = ['geometry_file', 'camera_geometry_file', 'camera_mounts_file', 'course_length_m']
    defaults = {'use_sim_time': 'false', 'surface': 'pavement', 'start_edge_gap_m': '0.0', 'speed_fraction': '1.0',
                'target_overshoot_m': '0.20', 'tape_width_m': '0.05', 'tape_distance_bias_m': '0.05',
                'race_timeout_s': '120.0', 'heading_fallback': 'false', 'use_confirmed_tape': 'false',
                'finish_odom_extension_m': '0.0', 'filter_rear_lane_jumps': 'false',
                'lane_filter': 'false', 'lane_lookahead_per_mps': '1.4',
                'race_steer_mode': '4ws', 'lane_rear_uphill': 'true'}
    parameters = {name: LaunchConfiguration(name) for name in required+list(defaults)}
    for name in ('course_length_m', 'start_edge_gap_m', 'speed_fraction', 'target_overshoot_m',
                 'tape_width_m', 'tape_distance_bias_m', 'race_timeout_s', 'finish_odom_extension_m',
                 'lane_lookahead_per_mps'):
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=float)
    for name in ('use_sim_time', 'heading_fallback', 'use_confirmed_tape', 'filter_rear_lane_jumps', 'lane_filter', 'lane_rear_uphill'):
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=bool)
    return LaunchDescription([DeclareLaunchArgument('lane_topic', default_value='/race/lane')]+[DeclareLaunchArgument(name) for name in required]+
        [DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()]+
        [Node(package='robot_navigation', executable='race_runner', output='screen', parameters=[parameters],
              remappings=[('/race/lane', LaunchConfiguration('lane_topic'))])])
