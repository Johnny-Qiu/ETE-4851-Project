"""Resolve geometry placeholders only; no tuning or assumed lock angle."""
import argparse
import json
import math
from pathlib import Path
import yaml
from robot_description.geometry import load_geometry, turning_radius


def render(template, geometry, cad, surface=None, tuning=None):
    radius=turning_radius(geometry)  # Must raise before using a Nav2 default radius.
    # Entire wheel disk sweep about the CAD steering pivot, including spindle offset.
    wheel_halfwidth=cad['wheel_width_m']/2
    half_x=geometry['wheelbase_m']/2+math.hypot(geometry['wheel_radius_m'],wheel_halfwidth)
    inboard=max(abs(v['wheel_offset'][1]) for v in cad['kinematics'].values())
    half_y=geometry['track_width_m']/2-inboard+math.hypot(geometry['wheel_radius_m'],wheel_halfwidth+inboard)
    half_x=max(half_x,cad['fixed_bounds_abs'][0]);half_y=max(half_y,cad['fixed_bounds_abs'][1])
    footprint=json.dumps([[half_x,half_y],[half_x,-half_y],[-half_x,-half_y],[-half_x,half_y]])
    def resolve(v):
        if isinstance(v,dict):return {k:resolve(x) for k,x in v.items()}
        if isinstance(v,list):return [resolve(x) for x in v]
        if v=='UNMEASURED_LOCK_RADIUS_M':return radius
        if v=='GEOMETRY_TOP_SPEED_MPS':return geometry['top_speed_mps_measured']
        if v=='CAD_GENERATED_FOOTPRINT':return footprint
        return v
    result=resolve(yaml.safe_load(template))
    if surface is not None:
        if surface not in ('pavement','grass'):raise ValueError('Unknown surface')
        maximum=geometry['drive_calibration'][surface]['throttle_speed_mps'][-1][1]
        controller=result['controller_server']['ros__parameters']['FollowPath']
        controller['vx_max']=maximum;controller['vx_min']=-maximum
    if tuning:apply_tuning(result,tuning)
    return result


def apply_tuning(parameters, specification):
    """Apply explicit benchmark candidates; measured geometry cannot be overridden."""
    from .nav2_schema_152 import SCHEMA
    controller={'FollowPath.'+key for key in ('time_steps','batch_size','model_dt','ax_max','ax_min','az_max','wz_max')}
    controller|={'FollowPath.'+name+'.cost_weight' for name in ('CostCritic','PathAlignCritic','PathFollowCritic','GoalCritic','GoalAngleCritic','PathAngleCritic','ConstraintCritic')}
    controller|={'goal_checker.xy_goal_tolerance','goal_checker.yaw_goal_tolerance'}
    controller|={'goal_checker.plugin','goal_checker.stateful','goal_checker.rot_stopped_velocity','goal_checker.trans_stopped_velocity'}
    controller|={'PathHandler.prune_distance','FollowPath.vx_std','FollowPath.wz_std','FollowPath.gamma','FollowPath.PathFollowCritic.offset_from_furthest'}
    costmap={'width','height','inflation_layer.inflation_radius','inflation_layer.cost_scaling_factor'}
    for node,overrides in specification.get('parameters',{}).items():
        allowed=controller if node=='controller_server' else costmap if node in ('local_costmap/local_costmap','global_costmap/global_costmap') else {'GridBased.reverse_penalty'} if node=='planner_server' else set()
        target=parameters
        for component in node.split('/'):target=target[component]
        target=target['ros__parameters']
        for key,value in overrides.items():
            if key not in allowed or key not in SCHEMA[node]:raise ValueError('Unreviewed tuning parameter: '+node+'.'+key)
            kind=SCHEMA[node][key][0]
            expected={'int':int,'float':float,'bool':bool,'str':str}[kind]
            if type(value) is not expected or (kind in ('int','float') and not math.isfinite(value)):raise ValueError('Wrong tuning type: '+key)
            if key=='goal_checker.plugin' and value not in ('nav2_controller::SimpleGoalChecker','nav2_controller::StoppedGoalChecker'):raise ValueError('Unreviewed goal checker plugin')
            if key.startswith('goal_checker.') and kind=='float' and value<=0:raise ValueError('Goal thresholds must be positive')
            parent=target;parts=key.split('.')
            for part in parts[:-1]:parent=parent.setdefault(part,{})
            parent[parts[-1]]=value
    controller=parameters['controller_server']['ros__parameters']
    mppi=controller['FollowPath']
    if abs(mppi['model_dt']-1/controller['controller_frequency'])>1e-8:raise ValueError('MPPI timestep must match command/controller period')
    if not 10<=mppi['time_steps']<=125 or not 100<=mppi['batch_size']<=10000:raise ValueError('Candidate size outside supported bounds')
    if parameters['planner_server']['ros__parameters']['GridBased'].get('reverse_penalty',2.)<1:raise ValueError('Reverse penalty must remain at least one')


def event_parameters(parameters, *, trader_staging=False):
    """Event-only handoff precision and fresh line-of-sight map delivery.

    Ordinary navigation candidates keep their benchmark configuration.
    Thresholds here are controller tolerances, not new physical measurements.
    """
    if trader_staging:
        planner=parameters['planner_server']['ros__parameters']
        planner['planner_plugins']=[*planner['planner_plugins'],'DockApproach']
        planner['DockApproach']=dict(planner['GridBased'],motion_model_for_search='DUBIN')
    controller=parameters['controller_server']['ros__parameters']
    controller['goal_checker_plugins']=['goal_checker','staging_goal_checker']
    controller['staging_goal_checker']=dict(plugin='nav2_controller::StoppedGoalChecker',stateful=False,
        xy_goal_tolerance=.10,yaw_goal_tolerance=.06,trans_stopped_velocity=.02,rot_stopped_velocity=.04)
    parameters['global_costmap']['global_costmap']['ros__parameters'].update(
        publish_frequency=5.,always_send_full_costmap=True)
    return parameters


def main():
    p=argparse.ArgumentParser()
    for key in ('geometry','template','cad-manifest','output'):p.add_argument('--'+key,required=True)
    p.add_argument('--surface',choices=['grass','pavement'],default='grass')
    p.add_argument('--tuning-file')
    args=p.parse_args()
    try:data=render(Path(args.template).read_text(),load_geometry(args.geometry),json.loads(Path(args.cad_manifest).read_text()),args.surface,json.loads(Path(args.tuning_file).read_text()) if args.tuning_file else None)
    except ValueError as exc:p.exit(2,str(exc)+'\n')
    Path(args.output).write_text(yaml.safe_dump(data,sort_keys=False))


if __name__=='__main__':main()
