"""Reviewed configured subset of Nav2 1.5.2 declarations, not a universal schema.

Unknown additions FAIL instead of being silently accepted as ROS overrides.
Each group points to its versioned declaration source. Runtime introspection
cannot prove acceptance of an override that a plugin has not consumed.
"""
BASE = 'https://github.com/ros-navigation/navigation2/blob/1.5.2/'
SOURCES = {
 'controller': BASE+'nav2_controller/src/parameter_handler.cpp',
 'twist': BASE+'nav2_util/include/nav2_util/twist_publisher.hpp',
 'mppi': BASE+'nav2_mppi_controller/src/optimizer.cpp',
 'mppi_controller': BASE+'nav2_mppi_controller/src/controller.cpp',
 'motion': BASE+'nav2_mppi_controller/include/nav2_mppi_controller/motion_models.hpp',
 'cost': BASE+'nav2_mppi_controller/src/critics/cost_critic.cpp',
 'angle': BASE+'nav2_mppi_controller/src/critics/path_angle_critic.cpp',
 'path': BASE+'nav2_controller/plugins/feasible_path_handler.cpp',
 'costmap': BASE+'nav2_costmap_2d/src/costmap_2d_ros.cpp',
 'static': BASE+'nav2_costmap_2d/plugins/static_layer.cpp',
 'obstacle': BASE+'nav2_costmap_2d/plugins/obstacle_layer.cpp',
 'planner': BASE+'nav2_planner/src/planner_server.cpp',
 'hybrid': BASE+'nav2_smac_planner/include/nav2_smac_planner/smac_planner_hybrid_impl.hpp',
 'map': BASE+'nav2_map_server/src/map_server.cpp',
 'ros': 'https://docs.ros.org/en/lyrical/Concepts/Intermediate/About-Parameters.html',
 'plugin': BASE+'nav2_mppi_controller/motion_models.xml',
}
# Exact key names used by this project. Plugin IDs are also checked against the
# INSTALLED 1.5.2 plugin XMLs, including critic and path-handler classes.
SCHEMA = {
 'controller_server': {
  'use_sim_time':('bool','ros'), 'odom_topic':('str','controller'),
  'enable_stamped_cmd_vel':('bool','twist'), 'controller_frequency':('float','controller'),
  'controller_plugins':('strings','controller'), 'progress_checker_plugins':('strings','controller'),
  'goal_checker_plugins':('strings','controller'), 'path_handler_plugins':('strings','controller'),
  'progress_checker.plugin':('str','controller'), 'goal_checker.plugin':('str','controller'),
  'PathHandler.plugin':('str','controller'), 'PathHandler.enforce_path_inversion':('bool','path'),
  'FollowPath.plugin':('str','controller'), 'FollowPath.motion_model':('str','mppi'),
  'FollowPath.ackermann.plugin':('str','plugin'), 'FollowPath.ackermann.min_turning_r':('float','motion'),
  'FollowPath.vy_max':('float','mppi'), 'FollowPath.vy_std':('float','mppi'),
  'FollowPath.vx_max':('float','mppi'), 'FollowPath.visualize':('bool','mppi_controller'),
  'FollowPath.critics':('strings','mppi'), 'FollowPath.CostCritic.consider_footprint':('bool','cost'),
  'FollowPath.PathAngleCritic.mode':('int','angle'),
 },
 'planner_server': {
  'use_sim_time':('bool','ros'), 'planner_plugins':('strings','planner'),
  'GridBased.plugin':('str','planner'), 'GridBased.motion_model_for_search':('str','hybrid'),
  'GridBased.minimum_turning_radius':('float','hybrid'),
  'GridBased.reverse_penalty':('float','hybrid'),
 },
 'map_server': {'use_sim_time':('bool','ros'), 'frame_id':('str','map')},
}
COSTMAP = {
 'use_sim_time':('bool','ros'), 'global_frame':('str','costmap'),
 'robot_base_frame':('str','costmap'), 'rolling_window':('bool','costmap'),
 'width':('int','costmap'), 'height':('int','costmap'), 'resolution':('float','costmap'),
 'footprint':('str','costmap'), 'track_unknown_space':('bool','costmap'),
 'plugins':('strings','costmap'), 'static_layer.plugin':('str','costmap'),
 'static_layer.map_subscribe_transient_local':('bool','static'),
 'obstacle_layer.plugin':('str','costmap'), 'obstacle_layer.observation_sources':('str','obstacle'),
 'obstacle_layer.scan.topic':('str','obstacle'), 'obstacle_layer.scan.data_type':('str','obstacle'),
 'obstacle_layer.scan.marking':('bool','obstacle'), 'obstacle_layer.scan.clearing':('bool','obstacle'),
 'obstacle_layer.scan.inf_is_valid':('bool','obstacle'),
 'obstacle_layer.scan.obstacle_max_range':('float','obstacle'),
 'obstacle_layer.scan.raytrace_max_range':('float','obstacle'),
 'inflation_layer.plugin':('str','costmap'),
}
SCHEMA['local_costmap/local_costmap'] = COSTMAP
SCHEMA['global_costmap/global_costmap'] = COSTMAP

# Additional 1.5.2 declarations used by dynamic global obstacles and stock BT.
SOURCES['navigator'] = BASE+'nav2_bt_navigator/src/bt_navigator.cpp'
SOURCES['behaviors'] = BASE+'nav2_behaviors/'
COSTMAP.update({
 'obstacle_layer.scan.sensor_frame':('str','obstacle'),
 'obstacle_layer.scan.observation_persistence':('float','obstacle'),
 'obstacle_layer.scan.min_obstacle_height':('float','obstacle'),
 'obstacle_layer.scan.max_obstacle_height':('float','obstacle'),
 'obstacle_layer.scan.obstacle_min_range':('float','obstacle'),
 'obstacle_layer.scan.raytrace_min_range':('float','obstacle'),
})
SCHEMA['bt_navigator'] = {
 'use_sim_time':('bool','ros'), 'global_frame':('str','navigator'),
 'robot_base_frame':('str','navigator'), 'odom_topic':('str','navigator'),
 'navigators':('strings','navigator'),
 'navigate_to_pose.plugin':('str','navigator'),
}
SCHEMA['behavior_server'] = {
 'use_sim_time':('bool','ros'), 'local_frame':('str','behaviors'),
 'global_frame':('str','behaviors'), 'robot_base_frame':('str','behaviors'),
 'local_costmap_topic':('str','behaviors'), 'global_costmap_topic':('str','behaviors'),
 'local_footprint_topic':('str','behaviors'), 'global_footprint_topic':('str','behaviors'),
 'behavior_plugins':('strings','behaviors'),
 'spin.plugin':('str','behaviors'), 'backup.plugin':('str','behaviors'),
 'wait.plugin':('str','behaviors'),
}
# Reviewed 1.5.2 optimizer.cpp getParams(): configured baseline, not tuned claims.
SCHEMA['controller_server'].update({
 'FollowPath.model_dt':('float','mppi'),
 'FollowPath.time_steps':('int','mppi'),
 'FollowPath.batch_size':('int','mppi'),
 'FollowPath.vx_min':('float','mppi'),
})

SOURCES['goal_checker']=BASE+'nav2_controller/plugins/simple_goal_checker.cpp'
SOURCES['stopped_goal_checker']=BASE+'nav2_controller/plugins/stopped_goal_checker.cpp'
SCHEMA['controller_server']['goal_checker.stateful']=('bool','goal_checker')
for key in ('rot_stopped_velocity','trans_stopped_velocity'):
    SCHEMA['controller_server']['goal_checker.'+key]=('float','stopped_goal_checker')
for key in ('plugin','stateful','xy_goal_tolerance','yaw_goal_tolerance','rot_stopped_velocity','trans_stopped_velocity'):
    # Both plugin instances use the same versioned declarations.
    if key in ('xy_goal_tolerance','yaw_goal_tolerance'):continue
    SCHEMA['controller_server']['staging_goal_checker.'+key]=SCHEMA['controller_server']['goal_checker.'+key]
COSTMAP.update({'publish_frequency':('float','costmap'),'always_send_full_costmap':('bool','costmap')})
SOURCES['inflation']=BASE+'nav2_costmap_2d/plugins/inflation_layer.cpp'
for key in ('ax_max','ax_min','az_max','wz_max'):
    SCHEMA['controller_server']['FollowPath.'+key]=('float','mppi')
for critic,source in [('CostCritic','cost'),('PathAlignCritic','align'),('PathFollowCritic','follow'),('GoalCritic','goal'),('GoalAngleCritic','goal_angle'),('PathAngleCritic','angle'),('ConstraintCritic','constraint')]:
    filenames={'align':'path_align','follow':'path_follow','goal':'goal','goal_angle':'goal_angle','constraint':'constraint'}
    if source in filenames:SOURCES[source]=BASE+'nav2_mppi_controller/src/critics/'+filenames[source]+'_critic.cpp'
    SCHEMA['controller_server']['FollowPath.'+critic+'.cost_weight']=('float',source)
for key in ('xy_goal_tolerance','yaw_goal_tolerance'):
    SCHEMA['controller_server']['goal_checker.'+key]=('float','goal_checker')
    SCHEMA['controller_server']['staging_goal_checker.'+key]=('float','goal_checker')
for key in ('inflation_radius','cost_scaling_factor'):
    COSTMAP['inflation_layer.'+key]=('float','inflation')
SCHEMA['controller_server']['PathHandler.prune_distance']=('float','path')
for key in ('vx_std','wz_std','gamma'):
    SCHEMA['controller_server']['FollowPath.'+key]=('float','mppi')
SCHEMA['controller_server']['FollowPath.PathFollowCritic.offset_from_furthest']=('int','follow')
