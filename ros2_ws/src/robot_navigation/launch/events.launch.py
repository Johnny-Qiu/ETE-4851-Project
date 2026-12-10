"""Game command authority; run alongside base/localization or sim.launch.py.

The map paths are deliberately required: the exit map must omit the geofence.
No referee start is synthesized by this launch.

controller:=mppi (default, Nav2 controller + BT) or simple (robot_navigation goal_follower: match2d's Dubins +
pure-pursuit follower; map_server and planner_server's global costmap still run). block_layout:=ccw|cw gives the
announced Event 3 blocks to the follower and the Evader. event_params_file:=<yaml> adds event_runner parameters
(anything else).
evader_profile:=typical|strong_short|strong_tall picks the Evader's match-day settings bundle (event_node).
trader_crab_dodge:=true (role trader, controller simple only; default false = the kill switch): the follower crab-dodges
a slower robot ahead going our way or an oncoming one (pass_planner.CrabDodge, FRIDAY_V5) and event_runner lets its
cmd_vel linear.y through. The base needs car.launch allow_crab:=true.
max_speed:= the simple follower's hard cap (m/s; /speed_limit only lowers it). Default by role: Evader 1.5 (its FLEE
speed; CoppeliaSim planner_1208d: at 1.0 the typical 1.0 m/s Hunter tailed it to 7 hits; match2d v10 typical 60
seeds x 2 heights: car 1.0 / 1.2 / 1.5 m/s = 83 / 95 / 97 % wins), others 1.0. The Evader keeps planning at 1.5 even
when capped lower (planning at 1.0 with a 1.0 car: 70 %).
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def follower_max_speed(get):
    """The simple follower's cap: max_speed if given, else the Evader's FLEE speed (1.5) or 1.0 for other roles."""
    return get('max_speed') or ('1.5' if get('role')=='evader' else '1.0')


def evader_options(get):
    """event_runner parameters from the Evader launch args ('' / 0 = leave the node's default)."""
    out={}
    if get('evader_profile'):out['evader_profile']=get('evader_profile')
    if float(get('evader_deploy_speed') or 0.)>0:out['evader_deploy_speed']=float(get('evader_deploy_speed'))
    if float(get('evader_flee_away_deg') or 0.)>0:out['evader_flee_away_deg']=float(get('evader_flee_away_deg'))
    if float(get('evader_flee_rollout') or 0.)>0:out['evader_flee_rollout']=float(get('evader_flee_rollout'))
    return out


def crab_dodge(get):
    """trader_crab_dodge applies to the Trader on the simple follower only."""
    on=get('trader_crab_dodge').lower() in ('true','1')
    if on and get('controller')!='simple':raise RuntimeError('trader_crab_dodge needs controller:=simple')
    return on and get('role')=='trader'


def navigation(context):
    share=Path(get_package_share_directory('robot_navigation'))
    get=lambda name:LaunchConfiguration(name).perform(context)
    keys=('geometry_file','surface','tuning_file','use_sim_time','forward_only','controller','block_layout','blocked_detour_s')
    launch_arguments={**{k:LaunchConfiguration(k) for k in keys},'map_file':LaunchConfiguration('geofence_map_file'),
                      'game_control':'true','event_role':LaunchConfiguration('role'),'max_speed':follower_max_speed(get),
                      'crab_dodge':'true' if crab_dodge(get) else 'false'}
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/nav2_initial.launch.py')),
                                     launch_arguments=launch_arguments.items())]


def runner(context):
    share=Path(get_package_share_directory('robot_navigation'))
    get=lambda name:LaunchConfiguration(name).perform(context)
    flag=lambda name:get(name).lower() in ('true','1')
    params=[{'use_sim_time':flag('use_sim_time'),'role':get('role'),
             'geometry_file':get('geometry_file'),
             'forward_only':flag('forward_only'),
             'align_deployment':flag('align_deployment'),
             'controller':get('controller'),
             'posts_file':str(share/'config/event_posts.json'),
             'geofence_map_file':get('geofence_map_file'),
             'exit_map_file':get('exit_map_file')}]
    if get('block_layout'):params[0]['evader_block_layout']=get('block_layout')
    if get('trader_block_layout'):params[0]['trader_block_layout']=get('trader_block_layout')
    params[0].update(evader_options(get))
    if crab_dodge(get):params[0]['allow_crab_nav']=True
    if get('event_params_file'):params.append(get('event_params_file'))
    return [Node(package='robot_navigation',executable='event_runner',output='screen',parameters=params)]


def generate_launch_description():
    share=Path(get_package_share_directory('robot_navigation'))
    args=[DeclareLaunchArgument('geometry_file'),DeclareLaunchArgument('geofence_map_file'),
          DeclareLaunchArgument('exit_map_file'),DeclareLaunchArgument('role',default_value='evader'),
          DeclareLaunchArgument('surface',default_value='grass'),DeclareLaunchArgument('tuning_file',default_value=str(share/'config/mppi_tuned.json')),
          DeclareLaunchArgument('use_sim_time',default_value='true'),DeclareLaunchArgument('forward_only',default_value='false'),
          DeclareLaunchArgument('align_deployment',default_value='true'),
          DeclareLaunchArgument('controller',default_value='mppi'),DeclareLaunchArgument('block_layout',default_value=''),
          DeclareLaunchArgument('max_speed',default_value=''),DeclareLaunchArgument('event_params_file',default_value=''),
          DeclareLaunchArgument('trader_block_layout',default_value=''),
          DeclareLaunchArgument('trader_crab_dodge',default_value='false',description='Trader crab dodge (simple follower; base allow_crab:=true)'),
          DeclareLaunchArgument('blocked_detour_s',default_value='0.0'),
          DeclareLaunchArgument('evader_deploy_speed',default_value='0.0',description='Evader drive to the hide (m/s); 0 = default 1.0'),
          DeclareLaunchArgument('evader_flee_away_deg',default_value='0.0',description='Evader T5 side-first flee when the first leg is within this angle of the Hunter; 0 = off'),
          DeclareLaunchArgument('evader_flee_rollout',default_value='0.0',description='Evader escape by simulated chase; value = our top speed (m/s, = max_speed); 0 = off'),
          DeclareLaunchArgument('evader_profile',default_value='',description='typical | strong_short | strong_tall (Evader match-day bundle)')]
    return LaunchDescription(args+[OpaqueFunction(function=navigation),OpaqueFunction(function=runner)])
