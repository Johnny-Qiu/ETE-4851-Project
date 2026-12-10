import json
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_description.geometry import load_geometry
from robot_navigation.parameters import render,event_parameters
from robot_navigation.bt_defaults import NAVIGATION_NODES, ackermann_replanning_tree


def start(context):
    if os.environ.get('ROS_DISTRO')!='lyrical':raise RuntimeError('Source /opt/ros/lyrical/setup.bash')
    get=lambda name:LaunchConfiguration(name).perform(context)
    share=Path(get_package_share_directory('robot_navigation'));cad=Path(get_package_share_directory('robot_description'))/'meshes/cad_manifest.json'
    # Refuse unknown lock before creating nodes or allowing Nav2's default radius.
    tuning=json.loads(Path(get('tuning_file')).read_text()) if get('tuning_file') else None
    params=render((share/'config/nav2_initial.yaml').read_text(),load_geometry(get('geometry_file')),json.loads(cad.read_text()),get('surface'),tuning)
    game=get('game_control').lower()=='true'
    sim_time=get('use_sim_time').lower()=='true'
    if game:params=event_parameters(params,trader_staging=sim_time and get('event_role')=='trader')
    bt_xml=ackermann_replanning_tree(get_package_share_directory('nav2_bt_navigator'),share,event_selectors=game)
    if get('forward_only').lower()=='true':
        from robot_navigation.forward_navigation import forward_parameters,forward_tree
        params=forward_parameters(params);bt_xml=forward_tree(bt_xml)
    for key,value in params.items():
        if 'ros__parameters' in value:value['ros__parameters']['use_sim_time']=sim_time
        else:value[key]['ros__parameters']['use_sim_time']=sim_time
    nodes=[]
    # Use a full parameter file so nested costmap node namespaces are honored.
    import tempfile,yaml
    output=Path(tempfile.gettempdir())/('agv_nav2_'+str(os.getpid())+'.yaml')
    output.write_text(yaml.safe_dump(params,sort_keys=False))
    # controller:=simple (2026-12-08, real car): keep map_server (geofence LoadMap) and planner_server (its global
    # costmap gives event_runner line of sight); goal_follower serves navigate_to_pose instead of the MPPI
    # controller + behavior tree. Same topics for event_runner either way.
    simple=get('controller')=='simple'
    if get('controller') not in ('mppi','simple'):raise RuntimeError('controller must be mppi or simple')
    if simple:
        # Nobody plans with it here: Smac Hybrid's lookup table took 18 s to configure on the desktop. NavFn is instant.
        params['planner_server']['ros__parameters']['GridBased']={'plugin':'nav2_navfn_planner::NavfnPlanner'}
        output.write_text(yaml.safe_dump(params,sort_keys=False))
    navigation=[(n,p) for n,p in NAVIGATION_NODES if not simple or n in ('map_server','planner_server')]
    if simple:
        remaps=[('cmd_vel','/nav2/cmd_vel')] if game else []
        nodes.append(Node(package='robot_navigation',executable='goal_follower',name='goal_follower',output='screen',
                          remappings=remaps,parameters=[{'posts_file':str(share/'config/event_posts.json'),
                                                         'block_layout':get('block_layout'),
                                                         'use_sim_time':sim_time,
                                                         'max_speed':float(get('max_speed')),
                                                         'blocked_detour_s':float(get('blocked_detour_s') or 0.0),
                                                         'crab_dodge':get('crab_dodge').lower() in ('true','1')}]))
    for name,package in navigation:
        extra={'yaml_filename':str(Path(get('map_file')).resolve(strict=True))} if name=='map_server' else {}
        if name=='bt_navigator':extra={'default_nav_to_pose_bt_xml':bt_xml}
        remaps=[('/cmd_vel','/nav2/cmd_vel')] if get('game_control').lower()=='true' else []
        nodes.append(Node(package=package,executable=name,name=name,output='screen',parameters=[str(output),extra],remappings=remaps))
    nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='navigation_lifecycle',output='screen',parameters=[{'use_sim_time':sim_time,'autostart':True,'node_names':[name for name,_ in navigation]}]))
    return nodes


def generate_launch_description():
    profile=str(Path(get_package_share_directory('robot_navigation'))/'config/mppi_tuned.json')
    return LaunchDescription([DeclareLaunchArgument('crab_dodge',default_value='false',description='goal_follower: Trader crab dodge (pass_planner.CrabDodge, FRIDAY_V5); events.launch.py sets it for role trader only'),DeclareLaunchArgument('blocked_detour_s',default_value='0.0',description='goal_follower: back up and go round after the LiDAR safety stop held us this long (s); 0 = off'),DeclareLaunchArgument('geometry_file'),DeclareLaunchArgument('surface',default_value='grass'),DeclareLaunchArgument('tuning_file',default_value=profile),DeclareLaunchArgument('map_file'),DeclareLaunchArgument('game_control',default_value='false'),DeclareLaunchArgument('event_role',default_value=''),DeclareLaunchArgument('use_sim_time',default_value='true'),DeclareLaunchArgument('forward_only',default_value='false'),DeclareLaunchArgument('controller',default_value='mppi'),DeclareLaunchArgument('block_layout',default_value=''),DeclareLaunchArgument('max_speed',default_value='1.0'),OpaqueFunction(function=start)])
