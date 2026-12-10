"""Real-car base: base_node + static base_link -> imu_link (IMU axes remapped in FW9, so identity).
The base_link -> laser TF comes from johnny/start_lidar_tf.sh (already started by start_all.sh).

    ros2 launch robot_hardware base.launch.py surface:=grass heading_hold:=true
    safety_creep_mps:=0.10 lets slow forward requests (the Event 4 dock, 0.08 m/s) through the LiDAR reflex.
    allow_crab:=true: cmd_vel linear.y steers both axles the same way (crab); default false ignores linear.y.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [DeclareLaunchArgument('surface', default_value='pavement'),
            DeclareLaunchArgument('safety', default_value='true'),
            DeclareLaunchArgument('safety_creep_mps', default_value='0.0'),
            DeclareLaunchArgument('allow_crab', default_value='false'),
            DeclareLaunchArgument('crab_hold_kp', default_value='3.0'),     # = base_node defaults (J40b best runs 2026-12-10)
            DeclareLaunchArgument('crab_hold_max', default_value='1.2'),
             DeclareLaunchArgument('heading_hold', default_value='false'),
             DeclareLaunchArgument('heading_hold_blend', default_value='false'),
             DeclareLaunchArgument('heading_hold_keep_target', default_value='false')]
    base = Node(package='robot_hardware', executable='base_node', output='screen',
                parameters=[{'surface': LaunchConfiguration('surface'),
                             'safety': LaunchConfiguration('safety'),
                             'safety_creep_mps': ParameterValue(LaunchConfiguration('safety_creep_mps'), value_type=float),
                             'allow_crab': ParameterValue(LaunchConfiguration('allow_crab'), value_type=bool),
                             'crab_hold_kp': ParameterValue(LaunchConfiguration('crab_hold_kp'), value_type=float),
                             'crab_hold_max': ParameterValue(LaunchConfiguration('crab_hold_max'), value_type=float),
                             'heading_hold': LaunchConfiguration('heading_hold'),
                             'heading_hold_blend': LaunchConfiguration('heading_hold_blend'),
                             'heading_hold_keep_target': LaunchConfiguration('heading_hold_keep_target')}])
    imu_tf = Node(package='tf2_ros', executable='static_transform_publisher',
                  arguments=['--frame-id', 'base_link', '--child-frame-id', 'imu_link'])
    return LaunchDescription(args + [base, imu_tf])
