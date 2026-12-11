"""Real car for Events 3/4, everything on our side of event_runner:
map -> odom from the known start pose (EKF odom starts at 0 where the car is when car.launch.py starts),
LiDAR tracker in `map` with the known posts, game adapter (/simulation/game_observations), beeper.
Start car.launch.py first (base node + EKF), with the car on its start pose.

    ros2 launch robot_bringup game_car.launch.py start_x:=0.0 start_y:=0.0 start_yaw:=0.0
Event 4: the game adapter fits the U posts in each scan and gives the Trader its tags (post_tags:=true, default).
post_localize:=true also lets those fits move map -> odom (the adapter broadcasts it instead of the static start
pose); default false (Event 3 shares this launch). Event 4 MUST pass post_localize:=true: trader2d 2026-12-09 traffic
seeds 0-39 navigating on odometry = 0/40, with the fits 40/40 (johnny/event4/test_logs/2026-12-09_event4_localization).
Then: ros2 service call /game/start std_srvs/srv/Trigger    (referee start)
Event 3 camera gate (2026-12-09, default off): camera_gate:=true camera_weights:=<NCNN export or .pt> starts the YOLO
opponent detector (front + rear) and lets the adapter add camera tracks only behind known blocks/posts
(robot_perception/camera_gate.py). camera_block_layout:=ccw|cw (the coin flip), '' = both layouts.
Event 4 rear guard (2026-12-10, default off): rear_guard:=true camera_weights:=<weights> runs the detector on the rear
camera (only the rear one unless camera_gate is on) and sends the nearest rear robot range to the Trader as
rear_robot_m; the Trader holds a reverse for it only with TRADER_REAR_HOLD_S set (trader.py; holds while a robot is behind, never reverses toward it).
Range = the box bottom edge on the ground plane (camera_geometry.json; opponents are at most ~1 x 1 ft).
rear_camera_pitch_down_deg / rear_camera_height_m override the calibrated rear mount (J33 re-tilt; -99 / 0 = the file).
Codex's Nav2 + event_runner for the real car still need a wall-clock mode (TASKS.md request).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    posts = os.path.join(get_package_share_directory('robot_navigation'), 'config', 'event_posts.json')
    args = [DeclareLaunchArgument(n, default_value=d) for n, d in
            (('start_x', '0.0'), ('start_y', '0.0'), ('start_yaw', '0.0'), ('posts_file', posts),
             ('beeper_line', 'GPIO26'), ('beeper_dry_run', 'true'), ('post_tags', 'true'), ('post_localize', 'false'),  # dry run until J11 wires the buzzer
             # LiDAR tracker reach (2026-12-09): 8 m / 3 points sees a car only inside ~8 m; candidate 12 m with
             # 2 points beyond 8 m waits on the CoppeliaSim check (TASKS SIM REQUEST)
             ('tracker_max_range', '8.0'), ('tracker_far_min_points', '3'), ('tracker_far_range', '8.0'),
             # 15.24 = event field half-size (event_common.BOUND): ignore clusters outside it (0.0 = off)
             ('tracker_field_half_m', '0.0'),
             # Hide ground-clutter tracks (J30 / J36 on grass; tracking.ClutterFilter). Off until J36 / J30 pass with it
             ('tracker_clutter_filter', 'false'),
             # Drop the grass ring of the tilted LiDAR plane (tracking.GroundRing, J36(c) 2026-12-10). Default off
             ('tracker_ground_cut', 'false'),
             # Known-post margin (tracking.Tracker post_margin): 0.3 default; Event 4 drill 0.6 (12-11). Not for Event 3
             ('tracker_post_margin', '0.3'),
             # Tracker input: '/scan' (raw) or '/scan_filtered' (grass-dot filter from start_all.sh, 2026-12-11)
             ('tracker_scan_topic', '/scan'),
             # PostLocalizer map-correction guards (0 = off; robot_perception/post_fit.py PostLocalizer, 2026-12-09)
             ('post_fix_min_inliers', '0'), ('post_fix_max_turn_rad_s', '0.2'), ('post_fix_gate_m', '0.0'),
             ('post_fix_gate_deg', '0.0'),
             # Event 4 occupied posts (2026-12-10): a robot docked in a pocket is a known_post track, so without this
             # occupied_posts is never set on the car. -1 = off (old); 0.10 = count tracks >= 0.10 m past the opening line
             ('post_occupied_outward_m', '-1.0'),
             # Event 4 camera seed (2026-12-11, default off): needs johnny/event4/post_tag_node.py running (e4_start.sh)
             ('camera_post_seed', 'false'),
             # Event 3 camera gate (default off): detector weights on the Pi, coin-flip layout, assumed robot height
             # (range from the box top when its base is hidden behind a block)
             ('camera_gate', 'false'), ('camera_weights', ''), ('camera_block_layout', ''),
             ('camera_target_height_m', '0.30'), ('camera_confidence', '0.25'), ('camera_imgsz', '640'),
             ('rear_guard', 'false'), ('rear_camera_pitch_down_deg', '-99.0'), ('rear_camera_height_m', '0.0'))]
    L = LaunchConfiguration
    return LaunchDescription(args + [
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom_start_pose',
             condition=UnlessCondition(L('post_localize')),
             arguments=['--x', L('start_x'), '--y', L('start_y'), '--yaw', L('start_yaw'),
                        '--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='robot_perception', executable='tracker_node', output='screen',
             parameters=[{'frame': 'map', 'posts_file': L('posts_file'),
                          'max_range': ParameterValue(L('tracker_max_range'), value_type=float),
                          'far_min_points': ParameterValue(L('tracker_far_min_points'), value_type=int),
                          'far_range': ParameterValue(L('tracker_far_range'), value_type=float),
                          'field_half_m': ParameterValue(L('tracker_field_half_m'), value_type=float),
                          'clutter_filter': ParameterValue(L('tracker_clutter_filter'), value_type=bool),
                          'ground_cut': ParameterValue(L('tracker_ground_cut'), value_type=bool),
                          'post_margin': ParameterValue(L('tracker_post_margin'), value_type=float)}],
             remappings=[('scan', L('tracker_scan_topic'))]),
        Node(package='robot_bringup', executable='game_adapter', output='screen',
             parameters=[{'posts_file': L('posts_file'), 'post_tags': L('post_tags'),
                          'publish_map_odom': L('post_localize'), 'start_x': L('start_x'), 'start_y': L('start_y'),
                          'start_yaw': L('start_yaw'),
                          'post_fix_min_inliers': ParameterValue(L('post_fix_min_inliers'), value_type=int),
                          'post_fix_max_turn_rad_s': ParameterValue(L('post_fix_max_turn_rad_s'), value_type=float),
                          'post_fix_gate_m': ParameterValue(L('post_fix_gate_m'), value_type=float),
                          'post_fix_gate_deg': ParameterValue(L('post_fix_gate_deg'), value_type=float),
                          'camera_gate': ParameterValue(L('camera_gate'), value_type=bool),
                          'camera_block_layout': L('camera_block_layout'),
                          'camera_lidar_range_m': ParameterValue(L('tracker_max_range'), value_type=float),
                          'rear_guard': ParameterValue(L('rear_guard'), value_type=bool),
                          'post_occupied_outward_m': ParameterValue(L('post_occupied_outward_m'), value_type=float),
                          'camera_post_seed': ParameterValue(L('camera_post_seed'), value_type=bool)}]),
        Node(package='robot_perception', executable='opponent_detector_node', output='screen',
             condition=IfCondition(L('camera_gate')),
             parameters=[{'weights': L('camera_weights'),
                          'target_height_m': ParameterValue(L('camera_target_height_m'), value_type=float),
                          'confidence': ParameterValue(L('camera_confidence'), value_type=float),
                          'imgsz': ParameterValue(L('camera_imgsz'), value_type=int)}]),
        # rear guard without the camera gate: the rear camera only (half the Pi load of front + rear)
        Node(package='robot_perception', executable='opponent_detector_node', name='rear_detector', output='screen',
             condition=IfCondition(PythonExpression(["'", L('rear_guard'), "'.lower() == 'true' and '",
                                                     L('camera_gate'), "'.lower() != 'true'"])),
             parameters=[{'weights': L('camera_weights'), 'cameras': ['rear'],
                          'target_height_m': 0.0,   # range from the box bottom on the ground (the robot is behind us, not behind cover)
                          'rear_pitch_down_deg': ParameterValue(L('rear_camera_pitch_down_deg'), value_type=float),
                          'rear_height_m': ParameterValue(L('rear_camera_height_m'), value_type=float),
                          'confidence': ParameterValue(L('camera_confidence'), value_type=float),
                          'imgsz': ParameterValue(L('camera_imgsz'), value_type=int)}]),
        Node(package='robot_hardware', executable='beeper_node', output='screen',
             parameters=[{'line': L('beeper_line'), 'dry_run': L('beeper_dry_run')}]),
    ])
