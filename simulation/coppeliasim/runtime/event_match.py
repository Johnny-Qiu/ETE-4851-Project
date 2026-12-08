"""One explicitly started Events 3/4 integration run, with labelled fixtures.

Requires the dedicated stopped simulator and native pacer. Truth localization,
scripted opponents and oracle tag poses isolate strategy/actuation; none are
evidence of working real perception or real-car localization.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import TwistStamped
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from acceptance import Monitor,ROOT,windows_path
from robot_navigation.simulation_fixtures import docking_restarts,undock_travel


class MatchMonitor(Monitor):
    def __init__(self):
        super().__init__()
        self.referee=None;self.referee_wall=-math.inf;self.history=[];self.transitions=[]
        self.nav_commands=[]
        self.create_subscription(TwistStamped,'/nav2/cmd_vel',lambda msg:self.nav_commands.append(dict(t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
            vx=msg.twist.linear.x,vy=msg.twist.linear.y,wz=msg.twist.angular.z)),10)
        self.create_subscription(String,'/simulation/referee_status',self.report,10)
        self.start=self.create_client(Trigger,'/game/start')

    def report(self,msg):
        value=json.loads(msg.data);self.referee=value;self.referee_wall=time.monotonic()
        self.history.append(value)
        core=value.get('core',{});state=core.get('state')
        if state and (not self.transitions or self.transitions[-1]['state']!=state):
            self.transitions.append(dict(elapsed_s=value['elapsed_s'],state=state,pose=self.pose,result=core.get('result')))
            print(json.dumps(self.transitions[-1]),flush=True)


def approach_reverse(samples, start, end, staging):
    """Truth-path reverse before the first trade, using the full-match thresholds."""
    travel=0.
    farthest=0.
    for a,b in zip(samples,samples[1:]):
        dt=b['t']-a['t']
        overlap=min(b['t'],end)-max(a['t'],start)
        if dt<=0 or overlap<=0:continue
        dx=b['x']-a['x'];dy=b['y']-a['y']
        heading=a['yaw']+math.remainder(b['yaw']-a['yaw'],2*math.pi)/2
        if (dx*math.cos(heading)+dy*math.sin(heading))*overlap/dt < -1e-5:
            travel+=math.hypot(dx,dy)*overlap/dt
            if b['v']<-.03:
                farthest=max(farthest,math.hypot(b['x']-staging[0],b['y']-staging[1]))
    return travel,farthest


def fixtures(sim,scenario):
    """Ephemeral fixtures; never save them into the production scene."""
    body=sim.getObject('/AGV');pose=sim.getObjectPose(body,-1)
    x,y,yaw=scenario['start_pose'];pose[0]=x;pose[1]=y
    pose[3:]=[0.,0.,math.sin(yaw/2),math.cos(yaw/2)];sim.setObjectPose(body,-1,pose)
    for i,cover in enumerate(scenario.get('covers',[])):
        box=sim.createPrimitiveShape(sim.primitiveshape_cuboid,[cover['length_m'],cover['width_m'],cover['height_m']],0)
        sim.setObjectAlias(box,'ScenarioCover'+str(i));sim.setObjectPosition(box,-1,[cover['x'],cover['y'],cover['height_m']/2])
        sim.setObjectOrientation(box,-1,[0.,0.,cover['yaw']]);sim.setObjectInt32Param(box,sim.shapeintparam_static,1);sim.setObjectInt32Param(box,sim.shapeintparam_respondable,1)
        sim.setShapeColor(box,None,sim.colorcomponent_ambient_diffuse,[.4,.4,.4])
    if scenario.get('opponent'):
        cfg=scenario['opponent']
        box=sim.createPrimitiveShape(sim.primitiveshape_cuboid,[cfg['length_m'],cfg['width_m'],cfg['height_m']],0)
        sim.setObjectAlias(box,'ScriptedOpponent');sim.setObjectPosition(box,-1,[cfg['points'][0][0],cfg['points'][0][1],-2.])
        sim.setObjectInt32Param(box,sim.shapeintparam_static,1);sim.setObjectInt32Param(box,sim.shapeintparam_respondable,1)
        sim.setShapeColor(box,None,sim.colorcomponent_ambient_diffuse,[.2,.3,.8])
        sim.writeCustomDataBlock(box,'SIM_SCENARIO',sim.packTable(cfg))
        script=sim.createScript(sim.scripttype_simulation,(ROOT/'simulation/coppeliasim/lua/opponent.lua').read_text(),0,'lua')
        sim.setObjectParent(script,box,True);sim.setObjectAlias(script,'ScriptedMotion')
    for i,cfg in enumerate(scenario.get('traders',[])):
        # Scripted Event 4 traders on fixed timetables (keyframes), hidden until their first keyframe.
        box=sim.createPrimitiveShape(sim.primitiveshape_cuboid,[cfg['length_m'],cfg['width_m'],cfg['height_m']],0)
        sim.setObjectAlias(box,'ScriptedTrader'+str(i));sim.setObjectPosition(box,-1,[cfg['keyframes'][0][1],cfg['keyframes'][0][2],-2.])
        sim.setObjectInt32Param(box,sim.shapeintparam_static,1);sim.setObjectInt32Param(box,sim.shapeintparam_respondable,1)
        sim.setShapeColor(box,None,sim.colorcomponent_ambient_diffuse,[.8,.4,.1])
        sim.writeCustomDataBlock(box,'SIM_SCENARIO',sim.packTable(cfg))
        script=sim.createScript(sim.scripttype_simulation,(ROOT/'simulation/coppeliasim/lua/trader_opponent.lua').read_text(),0,'lua')
        sim.setObjectParent(script,box,True);sim.setObjectAlias(script,'ScriptedTraderMotion')


def main():
    p=argparse.ArgumentParser();p.add_argument('--scenario',required=True);p.add_argument('--output',required=True)
    p.add_argument('--sim-host',required=True);p.add_argument('--port',type=int,default=23010)
    p.add_argument('--surface',choices=['grass','pavement'],default='grass');p.add_argument('--perception-mode',choices=['oracle','tracker'],default='oracle')
    p.add_argument('--tuning-file',required=True)
    p.add_argument('--forward-only',action='store_true',help='Explicit QA candidate, not yet selected; forbidden for Trader')
    p.add_argument('--align-deployment',action=argparse.BooleanOptionalAction,default=None,help='Selected for Evader; --no-align-deployment replays old baseline')
    a=p.parse_args()
    if os.environ.get('WSL_DISTRO_NAME')!='AGV-Lyrical' or os.environ.get('ROS_DISTRO')!='lyrical':raise RuntimeError('AGV-Lyrical required')
    scenario_file=Path(a.scenario).resolve();scenario=json.loads(scenario_file.read_text())
    approach_post=scenario.get('approach_test_post')
    if approach_post and scenario['role']!='trader':raise ValueError('Approach test requires Trader')
    if a.align_deployment is None:a.align_deployment=scenario['role']=='evader'
    if a.forward_only and scenario['role']=='trader':raise ValueError('Trader forward-only departure is unvalidated')
    output=Path(a.output);output.mkdir(parents=True,exist_ok=True)
    client=RemoteAPIClient(host=a.sim_host,port=a.port);client.timeout=10
    sim=client.require('sim')
    if sim.getSimulationState()!=sim.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    scene=ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt';sim.loadScene(windows_path(scene));fixtures(sim,scenario)
    children=[];logs=[]
    def launch(command,name):
        log=(output/(name+'.log')).open('w');logs.append(log)
        child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);children.append(child);return child
    rclpy.init();monitor=MatchMonitor()
    result=dict(success=False,scenario=scenario,truth_localization=True,perception_mode=a.perception_mode,forward_only=a.forward_only,align_deployment=a.align_deployment,
                tag_source='oracle geometry gated by real front scan; not image detection',surface=a.surface,
                tuning=json.loads(Path(a.tuning_file).read_text()),scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest())
    result['source_revision']=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    sources=['simulation/coppeliasim/runtime/event_match.py','simulation/coppeliasim/lua/opponent.lua','simulation/coppeliasim/lua/trader_opponent.lua']
    sources+=['ros2_ws/src/robot_navigation/robot_navigation/'+name+'.py' for name in ('events','event_node','sim_game_inputs','parameters','simulation_fixtures','bridge','trader')]
    result['source_sha256']={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in sources}
    try:
        launch(['ros2','launch','robot_navigation','sim.launch.py',f'geometry_file:={ROOT}/johnny/config/robot_geometry.json',f'lidar_mount_file:={ROOT}/johnny/config/lidar_mount.json',f'sim_host:={a.sim_host}',f'sim_port:={a.port}','native_pacer:=true','truth_localization:=true',f'surface:={a.surface}'],'bridge')
        if not monitor.wait(lambda:monitor.pose is not None,25):raise RuntimeError('No fresh truth pose')
        if a.perception_mode=='tracker':
            launch(['ros2','run','robot_perception','tracker_node','--ros-args','-p','use_sim_time:=true','-p','frame:=map','-p',f'posts_file:={ROOT}/ros2_ws/src/robot_navigation/config/event_posts.json'],'tracker')
        launch([sys.executable,'-m','robot_navigation.sim_game_inputs','--ros-args','-p','use_sim_time:=true','-p',f'scenario_file:={scenario_file}','-p',f'geometry_file:={ROOT}/johnny/config/robot_geometry.json','-p',f'lidar_mount_file:={ROOT}/johnny/config/lidar_mount.json','-p',f'camera_geometry_file:={ROOT}/johnny/config/camera_geometry.json','-p',f'posts_file:={ROOT}/ros2_ws/src/robot_navigation/config/event_posts.json','-p',f'perception_mode:={a.perception_mode}'],'inputs')
        nav=launch(['ros2','launch','robot_navigation','events.launch.py',f'geometry_file:={ROOT}/johnny/config/robot_geometry.json',f'geofence_map_file:={ROOT}/simulation/coppeliasim/maps/events34_geofence.yaml',f'exit_map_file:={ROOT}/simulation/coppeliasim/maps/events34.yaml',f'role:={scenario["role"]}',f'surface:={a.surface}',f'tuning_file:={Path(a.tuning_file).resolve()}',f'forward_only:={str(a.forward_only).lower()}',f'align_deployment:={str(a.align_deployment).lower()}',f'trader_block_layout:={scenario.get("trader_block_layout","")}'],'events')
        if not monitor.ready(process=nav):raise RuntimeError('Nav2 failed to activate')
        if not monitor.wait(lambda:monitor.referee and monitor.start.service_is_ready(),10):raise RuntimeError('No simulation referee')
        monitor.spin(1.)
        if any(abs(row['v'])>.01 or abs(row['w'])>.01 for row in monitor.commands):raise RuntimeError('Motion commanded before explicit start')
        if any(math.dist((row['x'],row['y']),scenario['start_pose'][:2])>.05 for row in monitor.samples):raise RuntimeError('Car moved before explicit start')
        staged=['staging_goal_checker.'+k for k in ('plugin','stateful','xy_goal_tolerance','yaw_goal_tolerance','trans_stopped_velocity','rot_stopped_velocity')]
        result['prestart_motion_passed']=True;result['controller_parameters']=monitor.parameter_readback(['goal_checker_plugins']+staged)
        if a.forward_only or a.align_deployment or scenario['role']=='trader':
            from rcl_interfaces.srv import GetParameters
            client=monitor.create_client(GetParameters,'/planner_server/get_parameters')
            if not monitor.wait(client.service_is_ready,5):raise RuntimeError('No planner parameter service')
            request=GetParameters.Request();request.names=['GridBased.motion_model_for_search']
            if scenario['role']=='trader':request.names.append('DockApproach.motion_model_for_search')
            future=client.call_async(request)
            if not monitor.wait(future.done,5):raise RuntimeError('No planner model readback')
            result['planner_model']=future.result().values[0].string_value
            if scenario['role']=='trader':
                result['staging_planner_model']=future.result().values[1].string_value
                if result['staging_planner_model']!='DUBIN':raise RuntimeError('Trader staging planner missing')
            if a.forward_only and (result['planner_model']!='DUBIN' or result['controller_parameters']['FollowPath.vx_min']!=0.):raise RuntimeError('Forward-only candidate not applied')
            if not a.forward_only and (result['planner_model']!='REEDS_SHEPP' or result['controller_parameters']['FollowPath.vx_min']>=0.):raise RuntimeError('Expected reversible default planner and controller')
        if scenario['role']=='trader':
            actual=result['controller_parameters']
            if actual['staging_goal_checker.plugin']!='nav2_controller::StoppedGoalChecker' or actual['staging_goal_checker.stateful'] is not False or actual['staging_goal_checker.xy_goal_tolerance']>.10 or actual['staging_goal_checker.yaw_goal_tolerance']>.06:raise RuntimeError('Stopped staging checker not configured')
        future=monitor.start.call_async(Trigger.Request())
        if not monitor.wait(future.done,5) or not future.result().success:raise RuntimeError('Referee start refused')
        wall=time.monotonic();began=monitor.sim_time
        if not monitor.wait(lambda:monitor.referee and monitor.referee.get('core'),10):raise RuntimeError('Event adapter published no status after start; inspect events.log')
        def terminal():
            if any(child.poll() is not None for child in children):raise RuntimeError('A runtime process exited; inspect logs')
            if approach_post and monitor.referee and approach_post in monitor.referee.get('referee_visited',[]) and approach_post in monitor.referee.get('core',{}).get('visited',[]):return True
            if monitor.referee and monitor.referee.get('core',{}).get('state')=='DONE':return True
            if monitor.referee and monitor.referee.get('out_of_bounds'):return True
            if monitor.collisions:return True
            return False
        done=monitor.wait(terminal,scenario['maximum_wall_s'])
        result['real_time_factor']=(monitor.sim_time-began)/(time.monotonic()-wall)
        monitor.spin(.8);result['terminal_reached']=done;result['referee']=monitor.referee;result['transitions']=monitor.transitions
        core=monitor.referee.get('core',{}) if monitor.referee else {};outcome=core.get('result','')
        role=scenario['role'];ref=monitor.referee or {}
        hide=next((t['pose'] for t in monitor.transitions if t['state']=='HIDE'),None)
        extraction=bool(hide and monitor.pose[0]*hide[0]<0 and monitor.pose[1]*hide[1]<0)
        result['extraction_verified_from_truth_pose']=extraction
        won=(outcome=='extracted' and extraction and not ref.get('valid_hit')) if role=='evader' else (outcome=='valid_hit' and ref.get('valid_hit')) if role=='hunter' else (outcome.startswith('exited;') and len(ref.get('referee_visited',[]))==4 and set(core.get('visited',[]))==set(ref.get('referee_visited',[])))
        result.update(outcome=outcome,won=won,collision_steps=monitor.collisions,final_pose=monitor.pose)
        if role=='trader':
            policy=core.get('departure_policy');result['departure_policy']=policy
            geometry=dict(policy,posts=json.loads((ROOT/'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())) if policy else None
            checks=undock_travel(monitor.samples,ref.get('beeps',[]),ref.get('referee_start_s'),
                limit_m=policy['reverse_limit_m'] if policy else .25,minimum_turn_rad=policy['minimum_audited_turn_rad'] if policy else 0.,departure_geometry=geometry)
            result['undock_checks']=checks;result['undock_passed']=len(checks)==4 and all(c['passed'] for c in checks)
            result['route_reverse_passed']=not policy or all(c['additional_route_reverse_m']<=policy['route_reverse_limit_m'] and
                (c['additional_route_reverse_max_target_distance_m'] is None or c['additional_route_reverse_max_target_distance_m']<=policy['staging_reverse_zone_m']) for c in checks)
        result['sensor_hz']={key:(len(stamps)-1)/(max(stamps)-min(stamps)) if len(stamps)>1 and max(stamps)>min(stamps) else 0 for key,stamps in monitor.stamps.items()}
        gaps={key:sorted(b-a for a,b in zip(values,values[1:])) for key,values in monitor.arrivals.items()}
        result['arrival_gap_p95_wall_s']={key:values[min(len(values)-1,int(.95*len(values)))] if values else None for key,values in gaps.items()}
        limits={'wheel':.08,'imu':.08,'scan':.15,'front':.07,'rear':.07}
        result['timing_passed']=all(abs(result['sensor_hz'].get(k,0)-v)<=max(.5,.05*v) for k,v in dict(wheel=25,imu=25,scan=10,front=30,rear=30).items()) and .95<=result['real_time_factor']<=1.05
        result['delivery_passed']=all(result['arrival_gap_p95_wall_s'].get(k) is not None and result['arrival_gap_p95_wall_s'][k]<=limit for k,limit in limits.items())
        result['success']=bool(done and won and not ref.get('out_of_bounds',True) and monitor.collisions==0 and monitor.contact_messages>0 and time.monotonic()-monitor.referee_wall<.3 and result['timing_passed'] and result['delivery_passed'])
        if approach_post:
            states=[t['state'] for t in monitor.transitions]
            verified=ref.get('referee_visited')==[approach_post] and core.get('visited')==[approach_post]
            restarts=docking_restarts(states)
            result['approach_test']=dict(post=approach_post,credited=verified,realign_count=restarts)
            start=ref['referee_start_s']
            end=next((start+b['elapsed_s'] for b in ref['beeps'] if b.get('post')==approach_post and b.get('completed') and b.get('valid')),monitor.sim_time)
            staging=next(p['staging'] for p in geometry['posts'] if p['id']==approach_post)
            reverse,farthest=approach_reverse(monitor.samples,start,end,staging)
            route_ok=reverse<=policy['route_reverse_limit_m'] and farthest<=policy['staging_reverse_zone_m']
            result['approach_test'].update(route_reverse_m=reverse,reverse_max_stage_distance_m=farthest,route_passed=route_ok)
            result['success']=bool(done and verified and route_ok and restarts==0 and not ref.get('out_of_bounds',True)
                                   and monitor.collisions==0 and monitor.contact_messages>0 and result['timing_passed'] and result['delivery_passed'])
        elif role=='trader':result['success']=result['success'] and result['undock_passed'] and result['route_reverse_passed']
        if a.forward_only:
            result['forward_authority_passed']=all(row['v']>=-1e-8 for row in monitor.commands)
            result['success']=result['success'] and result['forward_authority_passed']
        if monitor.nav_commands:
            result['nav_command_range']={key:[min(row[key] for row in monitor.nav_commands),max(row[key] for row in monitor.nav_commands)] for key in ('vx','vy','wz')}
    except Exception as exc:result['error']=str(exc)
    finally:
        # Keep clock/bridge alive while Nav2 shuts down; then stop the bridge.
        for child in reversed(children):
            if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        for log in logs:log.close()
        if sim.getSimulationState()!=sim.simulation_stopped:sim.stopSimulation();sim.setStepping(False)
        monitor.destroy_node();rclpy.shutdown()
        (output/'result.json').write_text(json.dumps(result,indent=2))
        (output/'trace.json').write_text(json.dumps(dict(samples=monitor.samples,commands=monitor.commands,nav_commands=monitor.nav_commands,plans=monitor.plans,referee=monitor.history)))
        print(json.dumps(result,indent=2),flush=True)
    if not result['success']:raise SystemExit(1)


if __name__=='__main__':main()
