"""Deterministic scenario variation and honest outcome aggregation, no ROS."""
import copy
import math
import random


def scenarios(templates,n,seed):
    if type(n) is not int or n<1:raise ValueError('Positive per-role sample count required')
    rng=random.Random(seed);result=[]
    for role in ('evader','hunter','trader'):
        for index in range(n):
            value=copy.deepcopy(templates[role]);value['name']=f'{role}_{index+1:02d}_seed{seed}'
            value['start_pose']=[rng.uniform(-.25,.25),rng.uniform(-.25,.25),rng.uniform(-math.pi,math.pi)]
            value['benchmark']=dict(seed=seed,role_index=index+1,start_position_range_m=[-.25,.25],start_yaw_range_rad=[-math.pi,math.pi],
                note='Explicit QA staging variation around prescribed centre; not a measured start distribution or competition randomization rule')
            if role=='hunter':
                opponent=value['opponent'];opponent['points'][0]=[rng.uniform(1.6,2.4),rng.uniform(1.6,2.4)]
                opponent['parked_yaw']=math.atan2(-opponent['points'][0][1],-opponent['points'][0][0])
                opponent['move_at_s']=rng.uniform(87.,93.)
            if role=='evader':
                cover=value['covers'][0];cover['x']=rng.uniform(2.75,3.25);cover['y']=rng.uniform(2.75,3.25)
                opponent=value['opponent'];opponent['points'][0]=[rng.uniform(-4.25,-3.75),rng.uniform(3.75,4.25)]
                opponent['points'][1]=[cover['x']-.5,cover['y']+.46]
                opponent['points'][2]=[cover['x']+.46,cover['y']+.46]
                opponent['move_at_s']=rng.uniform(64.,66.)
            result.append(value)
    return result


def metrics(result):
    ref=result.get('referee',{});core=ref.get('core',{});role=result['scenario']['role']
    terminal=next((row for row in reversed(result.get('transitions',[])) if row['state']=='DONE'),None)
    time_used=terminal['elapsed_s'] if terminal else core.get('elapsed_s',ref.get('elapsed_s'))
    collisions=result.get('collision_steps');oob=ref.get('out_of_bounds')
    policy=bool(result.get('undock_passed',False) and result.get('route_reverse_passed',True)) if role=='trader' else True
    valid_policy_win=bool(result.get('won') and collisions==0 and oob is False and policy)
    return dict(name=result['scenario']['name'],role=role,acceptance_passed=result.get('success',False),
        objective_complete=bool(result.get('won')),policy_valid_win=valid_policy_win,
        time_used_s=time_used,collision_steps=collisions,out_of_bounds=oob,policy_passed=policy,
        score=dict(points=None,valid_trades=len(ref.get('referee_visited',[])),valid_hit=ref.get('valid_hit',False),
            extraction_verified=result.get('extraction_verified_from_truth_pose',False),shots_requested=core.get('shots'),
            note='Organizer point/penalty formula unconfirmed; actual achievements and policy validity reported separately'),
        maximum_departure_reverse_m=max((row['reverse_distance_m'] for row in result.get('undock_checks',[]) if 'reverse_distance_m' in row),default=None),
        outcome=result.get('outcome'),error=result.get('error'),timing_passed=result.get('timing_passed'),delivery_passed=result.get('delivery_passed'))


def aggregate(results,required_per_role,selected_roles=('evader','hunter','trader')):
    rows=[metrics(result) for result in results];roles={}
    for role in selected_roles:
        group=[row for row in rows if row['role']==role]
        roles[role]=dict(completed=len(group),required=required_per_role,
            acceptance_passes=sum(row['acceptance_passed'] for row in group),objective_completions=sum(row['objective_complete'] for row in group),
            policy_valid_wins=sum(row['policy_valid_win'] for row in group),
            out_of_bounds=sum(row['out_of_bounds'] is True for row in group),collision_runs=sum(bool(row['collision_steps']) for row in group),
            time_used_s=[row['time_used_s'] for row in group],valid_trades=[row['score']['valid_trades'] for row in group])
    return dict(completed=len(rows),required=len(selected_roles)*required_per_role,complete=all(v['completed']==required_per_role for v in roles.values()),roles=roles,runs=rows,
        scope='Fixed-seed QA variations, oracle observations/truth localization, native real-time plant. Small N cannot establish win probability. Failed scenarios retained. Points unconfirmed.')
