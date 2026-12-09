"""Real car for Events 3/4, everything on our side of event_runner:
map -> odom from the known start pose (EKF odom starts at 0 where the car is when car.launch.py starts),
LiDAR tracker in `map` with the known posts, game adapter (/simulation/game_observations), beeper.
Start car.launch.py first (base node + EKF), with the car on its start pose.

    ros2 launch robot_bringup game_car.launch.py start_x:=0.0 start_y:=0.0 start_yaw:=0.0
Event 4: the game adapter fits the U posts in each scan and gives the Trader its tags (post_tags:=true, default).
post_localize:=true also lets those fits move map -> odom (the adapter broadcasts it instead of the static start
pose); default false until a grass test (2026-12-08).
Then: ros2 service call /game/start std_srvs/srv/Trigger    (referee start)
Codex's Nav2 + event_runner for the real car still need a wall-clock mode (TASKS.md request).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    posts = os.path.join(get_package_share_directory('robot_navigation'), 'config', 'event_posts.json')
    args = [DeclareLaunchArgument(n, default_value=d) for n, d in
            (('start_x', '0.0'), ('start_y', '0.0'), ('start_yaw', '0.0'), ('posts_file', posts),
             ('beeper_line', 'GPIO17'), ('beeper_dry_run', 'true'), ('post_tags', 'true'), ('post_localize', 'false'))]  # dry run until J11 wires the buzzer
    L = LaunchConfiguration
    return LaunchDescription(args + [
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom_start_pose',
             condition=UnlessCondition(L('post_localize')),
             arguments=['--x', L('start_x'), '--y', L('start_y'), '--yaw', L('start_yaw'),
                        '--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='robot_perception', executable='tracker_node', output='screen',
             parameters=[{'frame': 'map', 'posts_file': L('posts_file')}]),
        Node(package='robot_bringup', executable='game_adapter', output='screen',
             parameters=[{'posts_file': L('posts_file'), 'post_tags': L('post_tags'),
                          'publish_map_odom': L('post_localize'), 'start_x': L('start_x'), 'start_y': L('start_y'),
                          'start_yaw': L('start_yaw')}]),
        Node(package='robot_hardware', executable='beeper_node', output='screen',
             parameters=[{'line': L('beeper_line'), 'dry_run': L('beeper_dry_run')}]),
    ])
