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
from rclpy.parameter import parameter_value_to_python
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import TwistStamped
from rclpy.clock import Clock, ClockType
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from acceptance import Monitor,ROOT,windows_path
# E4N_GEOMETRY_FILE (2026-12-10, harness only): the geometry the E4N run uses everywhere (bridge, game inputs, events).
# The bridge refuses a geometry that differs from the one AGV_Events34_Lyrical.ttt was built with (3d19249: lock 15.84 deg);
# johnny/config now carries the unmeasured 17.42 deg guess (b067093), so a run without a rebuilt scene pins
# simulation/coppeliasim/config/robot_geometry_scene_3d19249.json. Default: johnny/config/robot_geometry.json (unchanged).
GEOMETRY=Path(os.environ.get('E4N_GEOMETRY_FILE') or ROOT/'johnny/config/robot_geometry.json').resolve()
from robot_navigation.bridge_math import command_is_fresh, finite_command, reflex_status
from robot_navigation.simulation_fixtures import docking_restarts,undock_travel


DASHBOARD_TRACKER = {
    'hunter': dict(max_range=12.0, far_min_points=2, far_range=8.0, field_half_m=15.24),
    'evader': dict(max_range=8.0, far_min_points=3, far_range=8.0, field_half_m=0.0),
}
DASHBOARD_MAX_SPEED = {'hunter': 1.0, 'evader': 1.5}


class MatchMonitor(Monitor):
    def __init__(self, controller, record_tracks=False, event4_base=None, drive_status=False):
        super().__init__()
        self.event4_base = event4_base
        # E4N_DRIVE_STATUS (2026-12-10): base_node-shaped /drive/status from the Event4Base reflex at base_node's 2 Hz,
        # so game_core blocked_for (sim_game_inputs car_blocked_for) and goal_follower see the reflex as on the car.
        self.last_stop=False;self.last_limited_to=None;self.plant_reason='';self.wheel_vx=0.;self.status_rows=[]
        if event4_base is not None and drive_status:
            self.status_publisher=self.create_publisher(String,'/drive/status',10)
            self.create_subscription(String,'/simulation/e4n/plant_status',lambda m:setattr(self,'plant_reason',m.data),10)
            self.create_timer(.5,self.publish_drive_status,clock=Clock(clock_type=ClockType.STEADY_TIME))
            # Evidence: the blocked_for the Trader actually receives (sim_game_inputs observations).
            self.blocked_rows=[]
            self.create_subscription(String,'/simulation/game_observations',self.observed_blocked,10)
        self.base_request = None
        self.applied_commands = []
        if event4_base is not None:
            self.base_publisher = self.create_publisher(TwistStamped, '/simulation/e4n/applied_cmd_vel', 10)
            self.create_timer(event4_base.period_s, self.apply_base_request, clock=Clock(clock_type=ClockType.STEADY_TIME))
        if controller=='simple':self.states={key:self.states[key] for key in ('map_server','planner_server')}
        self.referee=None;self.referee_wall=-math.inf;self.history=[];self.transitions=[]
        self.nav_commands=[];self.contact_rows=[];self.opponent_rows=[];self.track_messages=0;self.max_tracks=0
        self.track_rows=[];self.record_tracks=record_tracks
        self.create_subscription(TwistStamped,'/nav2/cmd_vel',lambda msg:self.nav_commands.append(dict(t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
            vx=msg.twist.linear.x,vy=msg.twist.linear.y,wz=msg.twist.angular.z)),10)
        self.create_subscription(String,'/simulation/referee_status',self.report,10)
        self.create_subscription(String,'/simulation/opponent_state',self.opponent,20)
        self.create_subscription(String,'/perception/tracks',self.tracks,10)
        self.start=self.create_client(Trigger,'/game/start')

    def cmd(self, msg):
        super().cmd(msg)
        if self.event4_base is not None:
            twist = msg.twist
            if finite_command(twist.linear.x, twist.linear.y, twist.angular.z):
                self.base_request = (time.monotonic(), self.commands[-1]['t'], msg)

    def count(self, key, msg):
        super().count(key, msg)
        if key == 'wheel':
            self.wheel_vx = msg.twist.twist.linear.x
        if key == 'scan' and self.event4_base is not None:
            self.event4_base.update_scan(time.monotonic(), msg)

    def apply_base_request(self):
        now = time.monotonic()
        if self.base_request is None or not command_is_fresh(*self.base_request[:2], self.sim_time, now):
            self.last_stop=False;self.last_limited_to=None   # base_node: no fresh request = no safety stop
            return  # The bridge's original lease releases the last command.
        msg = self.base_request[2]
        raw = msg.twist
        v, w, limited, stopped = self.event4_base.apply(now, raw.linear.x, raw.angular.z)
        applied = TwistStamped()
        applied.header = msg.header
        applied.twist.linear.x = v
        applied.twist.linear.y = raw.linear.y
        applied.twist.angular.z = w
        self.base_publisher.publish(applied)
        self.applied_commands.append(dict(t=self.sim_time, v=v, w=w, safety_limited=limited, safety_stop=stopped))
        self.last_stop=bool(stopped);self.last_limited_to=abs(v) if limited else None

    def observed_blocked(self,msg):
        b=float(json.loads(msg.data).get('blocked_for') or 0.)
        if b>0 and (not self.blocked_rows or self.sim_time-self.blocked_rows[-1]['t']>=.25):self.blocked_rows.append(dict(t=self.sim_time,blocked_for=b))

    def publish_drive_status(self):
        reflex=self.event4_base.reflex
        clear=reflex.clear_distance if reflex is not None else math.inf
        data=reflex_status(self.plant_reason,self.wheel_vx,self.last_limited_to,self.last_stop,clear)
        self.status_publisher.publish(String(data=data))
        if self.last_stop:self.status_rows.append(dict(t=self.sim_time,safety_stop=True,clear_ahead=json.loads(data)['clear_ahead']))

    def contacts(self,msg):
        super().contacts(msg)
        batch=json.loads(msg.data)
        if batch.get('samples') or not self.contact_rows or batch['time']-self.contact_rows[-1]['time']>=.1:
            self.contact_rows.append(batch)

    def opponent(self,msg):
        value=json.loads(msg.data)
        if value.get('active'):
            self.opponent_rows.append(dict(value,t=value['time']))

    def tracks(self,msg):
        row=json.loads(msg.data)
        self.track_messages+=1
        self.max_tracks=max(self.max_tracks,len(row.get('tracks',[])))
        if self.record_tracks:self.track_rows.append(row)

    def node_parameters(self, node, names):
        client=self.create_client(GetParameters,f'/{node}/get_parameters')
        try:
            if not self.wait(client.service_is_ready,5):raise RuntimeError(f'No parameter service for {node}')
            request=GetParameters.Request();request.names=names
            future=client.call_async(request)
            if not self.wait(future.done,5):raise RuntimeError(f'No parameter readback from {node}')
            return dict(zip(names, map(parameter_value_to_python,future.result().values),strict=True))
        finally:
            self.destroy_client(client)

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
    p.add_argument('--controller',choices=['mppi','simple'],default='mppi')
    p.add_argument('--base-safety-creep',type=float,default=None,metavar='MPS',help="base_node LiDAR safety reflex on the sim base with this safety_creep_mps (car Event 4: 0.10), plus the car's game_core blocked_for in the game inputs; omit = neither (sim default, as before)")
    p.add_argument('--drive-model',action=argparse.BooleanOptionalAction,default=None,help='base_node DriveModel speed path on the sim base (15 %% throttle floor, realistic Event 4 clock); default: on for Trader, off otherwise')
    p.add_argument('--allow-crab',action='store_true',help='base_node allow_crab on the sim base: /cmd_vel linear.y -> same-phase (crab) steering (Event 4 passing)')
    p.add_argument('--inject-base-lua',action='store_true',help='run-only: load lua/base.lua from this checkout into the scene (implied by --allow-crab; use it on the crab-off arm of a paired test)')
    p.add_argument('--evader-profile',choices=['default','typical','strong_short','strong_tall'],default='default')
    p.add_argument('--friday',action='store_true',help='Use the Friday pinwheel field and independent Event 3 referee')
    p.add_argument('--dashboard',action='store_true',help='Apply Friday dashboard speed and tracker settings')
    p.add_argument('--tracker-param',action='append',default=[],metavar='NAME:=VALUE',help='extra tracker_node ROS parameter, e.g. max_range:=12.0 (repeatable)')
    p.add_argument('--forward-only',action='store_true',help='Explicit QA candidate, not yet selected; forbidden for Trader')
    p.add_argument('--align-deployment',action=argparse.BooleanOptionalAction,default=None,help='Selected for Evader; --no-align-deployment replays old baseline')
    a=p.parse_args()
    if os.environ.get('WSL_DISTRO_NAME')!='AGV-Lyrical' or os.environ.get('ROS_DISTRO')!='lyrical':raise RuntimeError('AGV-Lyrical required')
    scenario_file=Path(a.scenario).resolve();scenario=json.loads(scenario_file.read_text())
    throttle_floor = os.environ.get('E4N_THROTTLE_FLOOR') == '1'
    safety_reflex = os.environ.get('E4N_SAFETY_REFLEX') == '1'
    # C12: keep a traffic heat running after contact (trader2d parity: contacts become struck / own steps), default off
    continue_on_contact = os.environ.get('E4N_CONTINUE_ON_CONTACT') == '1'
    drive_status = os.environ.get('E4N_DRIVE_STATUS') == '1'   # base_node-shaped /drive/status + car_blocked_for (default off)
    traffic = bool(scenario.get('traders'))
    if continue_on_contact and (scenario['role'] != 'trader' or not traffic):
        p.error('E4N_CONTINUE_ON_CONTACT requires a Trader traffic scenario')
    event4_base = None
    if throttle_floor or safety_reflex:
        if scenario['role'] != 'trader' or a.surface != 'grass':
            p.error('E4N_THROTTLE_FLOOR and E4N_SAFETY_REFLEX require a grass Trader scenario')
        from event4_base import Event4Base
        event4_base = Event4Base(ROOT, throttle_floor=throttle_floor, safety_reflex=safety_reflex)
    if drive_status and (event4_base is None or not safety_reflex):
        p.error('E4N_DRIVE_STATUS requires E4N_SAFETY_REFLEX=1')
    if bool(scenario.get('friday')) != a.friday:raise ValueError('A Friday scenario requires --friday')
    if a.friday and (a.perception_mode!='tracker' or scenario['role'] not in ('hunter','evader')):
        raise ValueError('Friday matches require Event 3 with the native LiDAR tracker')
    if a.evader_profile!='default' and scenario['role']!='evader':raise ValueError('Evader profile requires Evader')
    if a.dashboard:
        if (not a.friday or a.controller!='simple' or a.tracker_param or a.align_deployment is not None or
                (scenario['role']=='evader' and a.evader_profile!='typical')):
            raise ValueError('Dashboard settings require Friday, simple, typical for Evader, and no tracker/deployment overrides')
        dashboard_tracker=DASHBOARD_TRACKER[scenario['role']]
        dashboard_speed=DASHBOARD_MAX_SPEED[scenario['role']]
        a.tracker_param=[f'{name}:={value}' for name,value in dashboard_tracker.items()]
    from event3_scenarios import check_controller_options
    check_controller_options(a.controller,a.forward_only)
    approach_post=scenario.get('approach_test_post')
    if approach_post and scenario['role']!='trader':raise ValueError('Approach test requires Trader')
    if a.align_deployment is None:a.align_deployment=scenario['role']=='evader'
    if a.drive_model is None:a.drive_model=scenario['role']=='trader' and event4_base is None   # C10 event4_base has its own floor
    if a.forward_only and scenario['role']=='trader':raise ValueError('Trader forward-only departure is unvalidated')
    output=Path(a.output).resolve();output.mkdir(parents=True,exist_ok=True)
    maps=ROOT/'simulation/coppeliasim/maps'
    geofence_map=maps/'events34_geofence.yaml';exit_map=maps/'events34.yaml'
    nav_options=[]
    if a.friday:
        from event3_scenarios import write_friday_geofence_map
        geofence_map=write_friday_geofence_map(geofence_map,output,scenario)
        exit_output=output/'exit_map';exit_output.mkdir(exist_ok=True)
        exit_map=write_friday_geofence_map(exit_map,exit_output,scenario)
        nav_options.append(f'block_layout:={scenario["block_layout"]}')
        if scenario['role']=='evader':
            parameters=output/'event_parameters.yaml'
            parameters.write_text(f'/**:\n  ros__parameters:\n    evader_hide_seed: {scenario["seed"]}\n')
            nav_options.append(f'event_params_file:={parameters}')
    if a.evader_profile!='default':nav_options.append(f'evader_profile:={a.evader_profile}')
    if a.dashboard:
        nav_options.append(f'max_speed:={dashboard_speed}')
    else:
        if os.environ.get('EVENT3_MAX_SPEED'):nav_options.append(f'max_speed:={float(os.environ["EVENT3_MAX_SPEED"])}')
        if os.environ.get('EVENT3_EVADER_DEPLOY_SPEED'):nav_options.append(f'evader_deploy_speed:={float(os.environ["EVENT3_EVADER_DEPLOY_SPEED"])}')
        if os.environ.get('EVENT3_EVADER_FLEE_AWAY_DEG'):nav_options.append(f'evader_flee_away_deg:={float(os.environ["EVENT3_EVADER_FLEE_AWAY_DEG"])}')
        if os.environ.get('EVENT3_EVADER_FLEE_ROLLOUT'):nav_options.append(f'evader_flee_rollout:={float(os.environ["EVENT3_EVADER_FLEE_ROLLOUT"])}')
        if os.environ.get('EVENT3_BLOCKED_DETOUR'):nav_options.append(f'blocked_detour_s:={float(os.environ["EVENT3_BLOCKED_DETOUR"])}')
    client=RemoteAPIClient(host=a.sim_host,port=a.port);client.timeout=10
    sim=client.require('sim')
    if sim.getSimulationState()!=sim.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    scene=ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt';sim.loadScene(windows_path(scene));fixtures(sim,scenario)
    if a.friday or traffic:
        body=sim.getObject('/AGV')
        cfg=sim.unpackTable(sim.readCustomDataBlock(body,'LYRICAL_CONFIG'))
        cfg['simulationOnly']['contactTelemetry']=True   # per-step contact aliases (C12: which body we touched)
        # The Friday game launch uses the LiDAR tracker and has no camera detector.
        if a.friday:cfg['simulationOnly']['skipCameraRendering']=True
        sim.writeCustomDataBlock(body,'LYRICAL_CONFIG',sim.packTable(cfg))
        # Inject run-only telemetry without resaving the calibrated production scene.
        sim.setScriptStringParam(sim.getObject('/AGV/LyricalSensors'),sim.scriptstringparam_text,
                                 (ROOT/'simulation/coppeliasim/lua/sensors.lua').read_text())
    if a.allow_crab or a.inject_base_lua:
        # Crab needs the base plant from this checkout (the calibrated scene carries an older base.lua); run-only, not resaved.
        sim.setScriptStringParam(sim.getObject('/AGV/LyricalBase'),sim.scriptstringparam_text,(ROOT/'simulation/coppeliasim/lua/base.lua').read_text())
    children=[];logs=[]
    def launch(command,name):
        log=(output/(name+'.log')).open('w');logs.append(log)
        child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);children.append(child);return child
    rclpy.init();monitor=MatchMonitor(a.controller,record_tracks=a.friday,event4_base=event4_base,drive_status=drive_status);match_end_t=None
    result=dict(success=False,scenario=scenario,truth_localization=True,perception_mode=a.perception_mode,forward_only=a.forward_only,align_deployment=a.align_deployment,
                tag_source='oracle geometry gated by real front scan; not image detection',surface=a.surface,controller=a.controller,
                base_safety=None if a.base_safety_creep is None else dict(reflex=True,creep_mps=a.base_safety_creep,car_blocked_for=True),drive_model=a.drive_model,allow_crab=a.allow_crab,inject_base_lua=a.allow_crab or a.inject_base_lua,
                evader_profile=a.evader_profile,friday=a.friday,camera_rendering=not a.friday,
                tuning=json.loads(Path(a.tuning_file).read_text()) if a.controller=='mppi' else None,
                scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest())
    if a.friday:result['dashboard']=a.dashboard
    result['source_revision']=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    sources=['simulation/coppeliasim/runtime/event_match.py','simulation/coppeliasim/lua/opponent.lua','simulation/coppeliasim/lua/trader_opponent.lua']
    if scenario['role'] == 'trader':
        result['e4n_base'] = dict(throttle_floor=throttle_floor, safety_reflex=safety_reflex, floor_mps=event4_base.floor_mps,
                                  floor_override=os.environ.get('E4N_FLOOR_MPS') or None, drive_status=drive_status)
    if event4_base is not None:
        sources += ['simulation/coppeliasim/runtime/event4_base.py', 'simulation/coppeliasim/runtime/event4_bridge.launch.py',
                    'ros2_ws/src/robot_hardware/robot_hardware/drive_model.py',
                    'ros2_ws/src/robot_hardware/robot_hardware/safety.py']
    sources+=['ros2_ws/src/robot_navigation/robot_navigation/'+name+'.py' for name in ('events','event_node','sim_game_inputs','parameters','simulation_fixtures','bridge','trader')]
    if a.friday:
        sources+=['simulation/coppeliasim/lua/sensors.lua','simulation/coppeliasim/runtime/event3_scenarios.py',
                  'simulation/coppeliasim/runtime/event3_friday_batch.py','simulation/coppeliasim/runtime/event3_friday_evidence.py']
        sources+=['ros2_ws/src/robot_navigation/robot_navigation/'+name+'.py' for name in ('evader','hunter','goal_follower','friday_referee')]
        sources+=['ros2_ws/src/robot_perception/robot_perception/'+name+'.py' for name in ('tracking','tracker_node')]
        sources+=['ros2_ws/src/robot_navigation/launch/'+name+'.launch.py' for name in ('events','nav2_initial')]
    if a.dashboard:
        sources+=['johnny/drive_dashboard/event_runner.py','ros2_ws/src/robot_bringup/launch/game_car.launch.py']
    result['source_sha256']={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in sources}
    try:
        if event4_base is not None:   # C10 opt-ins (E4N_THROTTLE_FLOOR / E4N_SAFETY_REFLEX): its own bridge launch; the
            # bridge drive_model / reflex params (james/trader-sim) stay off so nothing is applied twice
            bridge = [str(Path(__file__).with_name('event4_bridge.launch.py'))] if event4_base is not None else ['robot_navigation', 'sim.launch.py']
            launch(['ros2','launch',*bridge,f'geometry_file:={GEOMETRY}',f'lidar_mount_file:={ROOT}/johnny/config/lidar_mount.json',f'sim_host:={a.sim_host}',f'sim_port:={a.port}','native_pacer:=true','truth_localization:=true',f'surface:={a.surface}',f'isolate_status:={str(drive_status).lower()}'],'bridge')
        else:
            launch(['ros2','launch','robot_navigation','sim.launch.py',f'geometry_file:={GEOMETRY}',f'lidar_mount_file:={ROOT}/johnny/config/lidar_mount.json',f'sim_host:={a.sim_host}',f'sim_port:={a.port}','native_pacer:=true','truth_localization:=true',f'surface:={a.surface}',*([] if a.base_safety_creep is None else ['safety_reflex:=true',f'safety_creep_mps:={a.base_safety_creep}']),*(['drive_model_speed:=true',f'drive_setup_file:={ROOT}/johnny/config/drive_setup.json'] if a.drive_model else []),*(['allow_crab:=true'] if a.allow_crab else [])],'bridge')
        if not monitor.wait(lambda:monitor.pose is not None,25):raise RuntimeError('No fresh truth pose')
        if a.perception_mode=='tracker':
            launch(['ros2','run','robot_perception','tracker_node','--ros-args','-p','use_sim_time:=true','-p','frame:=map','-p',f'posts_file:={ROOT}/ros2_ws/src/robot_navigation/config/event_posts.json',*[x for p in a.tracker_param for x in ('-p',p)]],'tracker')
            result['tracker_params']=list(a.tracker_param)
        launch([sys.executable,'-m','robot_navigation.sim_game_inputs','--ros-args','-p','use_sim_time:=true','-p',f'scenario_file:={scenario_file}','-p',f'geometry_file:={GEOMETRY}','-p',f'lidar_mount_file:={ROOT}/johnny/config/lidar_mount.json','-p',f'camera_geometry_file:={ROOT}/johnny/config/camera_geometry.json','-p',f'posts_file:={ROOT}/ros2_ws/src/robot_navigation/config/event_posts.json','-p',f'perception_mode:={a.perception_mode}',*([] if a.base_safety_creep is None and not drive_status else ['-p','car_blocked_for:=true'])],'inputs')
        launched=time.monotonic()
        nav=launch(['ros2','launch','robot_navigation','events.launch.py',f'geometry_file:={GEOMETRY}',f'geofence_map_file:={geofence_map}',f'exit_map_file:={exit_map}',f'role:={scenario["role"]}',f'surface:={a.surface}',f'tuning_file:={Path(a.tuning_file).resolve()}',f'forward_only:={str(a.forward_only).lower()}',f'align_deployment:={str(a.align_deployment).lower()}',f'controller:={a.controller}',*([f'trader_block_layout:={scenario["trader_block_layout"]}'] if scenario.get('trader_block_layout') else []),*nav_options],'events')
        try:
            if not monitor.ready(seconds=60,process=nav):raise RuntimeError('Navigation lifecycle did not activate')
            if not monitor.wait(monitor.action.server_is_ready,10):raise RuntimeError('NavigateToPose action server unavailable')
        except RuntimeError as exc:
            raise RuntimeError(f'{exc} (events launch return code {nav.poll()})') from exc
        if not monitor.wait(lambda:monitor.referee and monitor.start.service_is_ready(),10):raise RuntimeError('No simulation referee')
        if a.perception_mode=='tracker' and not monitor.wait(lambda:monitor.track_messages>0,10):raise RuntimeError('LiDAR tracker is not publishing tracks')
        result['launch_to_ready_wall_s']=time.monotonic()-launched
        # Proof that TRADER_* settings reach the Trader (it logs none): the live event_runner's environment.
        from trader_env_probe import trader_env
        result['geometry_file']=str(GEOMETRY)
        result['trader_env']=trader_env();print('trader_env',json.dumps(result['trader_env']),flush=True)
        if a.friday:
            keys=['role','use_sim_time','evader_block_layout','evader_profile','evader_hide_seed']
            applied=monitor.node_parameters('event_runner',keys)
            result['event_parameters']=applied
            if applied['role']!=scenario['role'] or not applied['use_sim_time'] or applied['evader_block_layout']!=scenario['block_layout']:
                raise RuntimeError('The event runner did not apply the requested role, time source or layout')
            if scenario['role']=='evader' and (applied['evader_hide_seed']!=scenario['seed'] or
                                               applied['evader_profile']!=('' if a.evader_profile=='default' else a.evader_profile)):
                raise RuntimeError('The event runner did not apply the requested Evader seed and profile')
        if a.dashboard:
            tracker=monitor.node_parameters('lidar_tracker',['frame',*dashboard_tracker])
            result['tracker_parameters']=tracker
            if tracker!=dict(frame='map',**dashboard_tracker):
                raise RuntimeError('The LiDAR tracker did not apply the dashboard parameters')
        monitor.spin(1.)
        if any(abs(row['v'])>.01 or abs(row['w'])>.01 for row in monitor.commands):raise RuntimeError('Motion commanded before explicit start')
        if any(math.dist((row['x'],row['y']),scenario['start_pose'][:2])>.05 for row in monitor.samples):raise RuntimeError('Car moved before explicit start')
        staged=['staging_goal_checker.'+k for k in ('plugin','stateful','xy_goal_tolerance','yaw_goal_tolerance','trans_stopped_velocity','rot_stopped_velocity')]
        result['prestart_motion_passed']=True
        if a.controller=='simple':
            result['controller_parameters']=monitor.node_parameters('goal_follower',['use_sim_time','plan_radius','max_speed','block_layout'])
            if not result['controller_parameters']['use_sim_time']:raise RuntimeError('Goal follower is not using simulation time')
            if a.dashboard and result['controller_parameters']['max_speed']!=dashboard_speed:
                raise RuntimeError('Goal follower did not apply the dashboard speed cap')
            result['planner_model']=monitor.node_parameters('planner_server',['GridBased.plugin'])['GridBased.plugin']
        else:
            result['controller_parameters']=monitor.parameter_readback(['goal_checker_plugins']+staged)
        if a.controller=='mppi' and (a.friday or a.forward_only or a.align_deployment or scenario['role']=='trader'):
            names=['GridBased.motion_model_for_search']
            if scenario['role']=='trader':names.append('DockApproach.motion_model_for_search')
            params=monitor.node_parameters('planner_server',names)
            result['planner_model']=params[names[0]]
            if scenario['role']=='trader':
                result['staging_planner_model']=params[names[1]]
                if result['staging_planner_model']!='DUBIN':raise RuntimeError('Trader staging planner missing')
            if a.forward_only and (result['planner_model']!='DUBIN' or result['controller_parameters']['FollowPath.vx_min']!=0.):raise RuntimeError('Forward-only candidate not applied')
            if not a.forward_only and (result['planner_model']!='REEDS_SHEPP' or result['controller_parameters']['FollowPath.vx_min']>=0.):raise RuntimeError('Expected reversible default planner and controller')
        if scenario['role']=='trader' and a.controller=='mppi':
            actual=result['controller_parameters']
            if actual['staging_goal_checker.plugin']!='nav2_controller::StoppedGoalChecker' or actual['staging_goal_checker.stateful'] is not False or actual['staging_goal_checker.xy_goal_tolerance']>.10 or actual['staging_goal_checker.yaw_goal_tolerance']>.06:raise RuntimeError('Stopped staging checker not configured')
        future=monitor.start.call_async(Trigger.Request())
        if not monitor.wait(future.done,5) or not future.result().success:raise RuntimeError('Referee start refused')
        wall=time.monotonic();began=monitor.sim_time
        if not monitor.wait(lambda:monitor.referee and monitor.referee.get('core'),10):raise RuntimeError('Event adapter published no status after start; inspect events.log')
        def terminal():
            for child,log in zip(children,logs,strict=True):
                if (status:=child.poll()) is not None:raise RuntimeError(f'{Path(log.name).name} exited with status {status}')
            if a.friday:return bool(monitor.referee and monitor.referee.get('referee_result'))
            if approach_post and monitor.referee and approach_post in monitor.referee.get('referee_visited',[]) and approach_post in monitor.referee.get('core',{}).get('visited',[]):return True
            if monitor.referee and monitor.referee.get('core',{}).get('state')=='DONE':return True
            if monitor.referee and monitor.referee.get('out_of_bounds'):return True
            if monitor.collisions and not continue_on_contact:return True
            return False
        done=monitor.wait(terminal,scenario['maximum_wall_s'])
        match_end_t=monitor.sim_time
        result['real_time_factor']=(monitor.sim_time-began)/(time.monotonic()-wall)
        monitor.spin(.8);result['terminal_reached']=done;result['referee']=monitor.referee;result['transitions']=monitor.transitions
        core=monitor.referee.get('core',{}) if monitor.referee else {};outcome=core.get('result','')
        role=scenario['role'];ref=monitor.referee or {}
        hide=next((t['pose'] for t in monitor.transitions if t['state']=='HIDE'),None)
        extraction=bool(hide and monitor.pose[0]*hide[0]<0 and monitor.pose[1]*hide[1]<0)
        result['extraction_verified_from_truth_pose']=extraction
        won=(outcome=='extracted' and extraction and not ref.get('valid_hit')) if role=='evader' else (outcome=='valid_hit' and ref.get('valid_hit')) if role=='hunter' else (outcome.startswith('exited;') and len(ref.get('referee_visited',[]))==4 and set(core.get('visited',[]))==set(ref.get('referee_visited',[])))
        if a.friday:
            result['core_outcome']=outcome
            outcome=ref.get('referee_result') or 'timeout_no_referee_result'
            other='hunter' if role=='evader' else 'evader'
            won=outcome.startswith(role+'_wins_') or outcome==other+'_out_of_bounds'
            result['perception_input']=dict(track_messages=monitor.track_messages,max_tracks_per_message=monitor.max_tracks,
                                            opponent_pose_samples=len(monitor.opponent_rows))
        result.update(outcome=outcome,won=won,collision_steps=monitor.collisions,final_pose=monitor.pose)
        if traffic:
            from contact_classes import classify_contacts
            result['continue_on_contact']=continue_on_contact
            result['contact_classes']=classify_contacts(monitor.contact_rows,monitor.samples)
        if drive_status:
            result['blocked_for']=dict(max_s=max((r['blocked_for'] for r in monitor.blocked_rows),default=0.),
                                       samples=len(monitor.blocked_rows),drive_status_stop_ticks=len(monitor.status_rows))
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
        limits={'wheel':.08,'imu':.08,'scan':.15};expected_hz={'wheel':25,'imu':25,'scan':10}
        if result['camera_rendering']:
            limits.update(front=.07,rear=.07);expected_hz.update(front=30,rear=30)
        result['timing_passed']=all(abs(result['sensor_hz'].get(k,0)-v)<=max(.5,.05*v) for k,v in expected_hz.items()) and .95<=result['real_time_factor']<=1.05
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
            try:os.killpg(child.pid,signal.SIGINT)
            except ProcessLookupError:pass
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                try:os.killpg(child.pid,signal.SIGKILL)
                except ProcessLookupError:pass
                child.wait()
        for log in logs:log.close()
        monitor.destroy_node();rclpy.shutdown()
        try:
            if sim.getSimulationState()!=sim.simulation_stopped:
                sim.stopSimulation();sim.setStepping(False)
                deadline=time.monotonic()+5
                while sim.getSimulationState()!=sim.simulation_stopped and time.monotonic()<deadline:time.sleep(.05)
        except Exception as exc:result['cleanup_error']=str(exc)
        trace=dict(samples=monitor.samples,commands=monitor.commands,nav_commands=monitor.nav_commands,
                   plans=monitor.plans,referee=monitor.history,contacts=monitor.contact_rows,
                   opponent=monitor.opponent_rows,match_end_t=match_end_t)
        if a.friday:trace['tracker']=monitor.track_rows
        if drive_status:trace['drive_status_stops']=monitor.status_rows;trace['blocked_for']=monitor.blocked_rows
        if event4_base is not None:
            trace['applied_commands'] = monitor.applied_commands
        (output/'trace.json').write_text(json.dumps(trace))
        if a.friday:
            from event3_friday_evidence import attach_evidence
            attach_evidence(output,result,trace)
        (output/'result.json').write_text(json.dumps(result,indent=2))
        print(json.dumps(result,indent=2),flush=True)
    if not result['success']:raise SystemExit(1)


if __name__=='__main__':main()
