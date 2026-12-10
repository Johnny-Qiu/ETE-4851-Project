"""Game/Nav2 adapter with single command authority at 25 Hz.

Nav2 commands MUST be remapped to /nav2/cmd_vel (game_control:=true).
Perception/referee observations use the same contract on car and simulation.
"""
import json
import math
import os
import random
import signal
from pathlib import Path
import time
from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import TwistStamped,PoseStamped
from nav_msgs.msg import OccupancyGrid,Odometry
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.srv import LoadMap
from std_msgs.msg import String
from robot_navigation.pass_planner import crab_lock_rad,crab_ok
from robot_navigation.event_common import rear_input
from tf2_ros import Buffer,TransformListener
from .events import Evader,Hunter,TradingPost,Observation,Track,inside,plan_posts
from .trader import PRESTAGE_HEADING_RAD,PRESTAGE_HEADING_SIMPLE_RAD
from .evader import EVADER_PROFILES
from robot_description.geometry import load_geometry,turning_radius
from .parameters import render
from .trader_departure import departure_policy


class EventNode(Node):
    def __init__(self):
        super().__init__('event_runner')
        if not self.has_parameter('use_sim_time'):self.declare_parameter('use_sim_time',False)
        self.declare_parameter('forward_only',False)
        self.forward_only=self.get_parameter('forward_only').value
        # Trader crab dodge (2026-12-10, default off): pass the follower's cmd_vel linear.y (crab) through, at most the
        # car's crab lock off the heading (/drive/status crab_lock_deg, else 15.84 deg). Set by events.launch.py trader_crab_dodge.
        self.declare_parameter('allow_crab_nav',False)
        self.allow_crab_nav=bool(self.get_parameter('allow_crab_nav').value)
        self.crab_lock=crab_lock_rad(None)
        self.declare_parameter('align_deployment',True)
        # controller simple (goal_follower) plans Dubins paths to the hide heading itself: the Evader's short align arcs
        # made it orbit the start for 26-33 s (CoppeliaSim C2 2026-12-08 re-run, MPPI ~4 s), park at DEPLOY_STOP
        # wherever it was at 50 s. So no align phase with the simple follower.
        self.declare_parameter('controller','mppi')
        self.align_deployment=self.get_parameter('align_deployment').value and self.get_parameter('controller').value!='simple'
        for key,value in [('role','evader'),('posts_file',''),('geometry_file',''),('exit_map_file',''),('geofence_map_file','')]:self.declare_parameter(key,value)
        geometry=load_geometry(self.get_parameter('geometry_file').value)
        share=Path(get_package_share_directory('robot_navigation'));cad=Path(get_package_share_directory('robot_description'))/'meshes/cad_manifest.json'
        parameters=render((share/'config/nav2_initial.yaml').read_text(),geometry,json.loads(cad.read_text()))
        footprint=json.loads(parameters['local_costmap']['local_costmap']['ros__parameters']['footprint'])
        self.own_size=(2*max(abs(p[0]) for p in footprint),2*max(abs(p[1]) for p in footprint))
        posts=json.loads(Path(self.get_parameter('posts_file').value).read_text())
        self.departure_policy=departure_policy(geometry,self.own_size,posts)
        # Evader settings per opponent (EVADER_TUNING_LOG.md v6): leave_mode early|patient, the opponent's sensor
        # field of view in degrees (180 = front-only LiDAR/camera) and its top speed relative to ours.
        # v8 (EVADER_TUNING_LOG.md): evader_v8 = stealth/wide escape routes + re-hide behind big cover (on vs the
        # slower teams, off vs the strong one); evader_opponent_range_m = the opponent's sensor range (0 = ours, 10 m).
        for key,value in [('evader_leave_mode','early'),('evader_hunter_fov_deg',360.),('evader_opponent_speed_ratio',1.),
                          ('evader_v8',False),('evader_opponent_range_m',0.)]:self.declare_parameter(key,value)
        self.evader_opponent=dict(leave_mode=self.get_parameter('evader_leave_mode').value,
                                  hunter_fov_deg=float(self.get_parameter('evader_hunter_fov_deg').value),
                                  hunter_speed=1.5*float(self.get_parameter('evader_opponent_speed_ratio').value),
                                  hunter_range=float(self.get_parameter('evader_opponent_range_m').value) or None)
        if self.get_parameter('evader_v8').value:
            self.evader_opponent.update(wide_routes=True,stealth=True,stall=True,stall_hold_undiscovered=True,
                                        stall_min_cover_m=.7,stall_retreat=False)
        # v10 (EVADER_TUNING_LOG.md, 2026-12-07): evader_opponent_tall = its sensor is above 8 in, so it sees over the
        # cinder blocks and the U posts (no cover hides us); evader_open_hide = park in the open 11-13 m out near a
        # centreline, facing the origin, instead of behind a block (vs the slower teams, short or tall);
        # evader_discover_cap_m = in the stationary minute react only to a Hunter within its range + this (99 = off);
        # evader_discover_s = how long it must head at us before we leave in the stationary minute.
        for key,value in [('evader_opponent_tall',False),('evader_open_hide',False),('evader_discover_cap_m',99.),
                          ('evader_discover_s',.3)]:self.declare_parameter(key,value)
        if self.get_parameter('evader_opponent_tall').value:self.evader_opponent.update(cover_hides=False)
        if self.get_parameter('evader_open_hide').value:
            self.evader_opponent.update(cover_hides=False,open_hide_r=(11.,12.,13.),max_escape=15.)
        cap=float(self.get_parameter('evader_discover_cap_m').value)
        self.evader_opponent.update(discover_cap_m=None if cap>=99 else cap,
                                    discover_s=float(self.get_parameter('evader_discover_s').value))
        # Event 3 pinwheel (docs/RULES_CHANGES.md, EVADER_TUNING_LOG.md v9): evader_block_layout ccw|cw = the referee's
        # coin flip ('' = blocks unknown, found by the scan). evader_hide_pick random = hide behind a block drawn at
        # random among the good ones (a fixed hide on a fixed field loses to any search passing it). The draw is
        # made once at launch (evader_hide_seed -1 = new draw) so a reset keeps it; the log says which way to
        # place the car.
        for key,value in [('evader_block_layout',''),('evader_blocks_file',''),('evader_hide_pick','best'),('evader_hide_seed',-1)]:self.declare_parameter(key,value)
        self.event_blocks=[]
        layout=self.get_parameter('evader_block_layout').value
        if layout:
            cfg=json.loads(Path(self.get_parameter('evader_blocks_file').value or share/'config/event_blocks.json').read_text())
            size=cfg['block_size_m']
            self.event_blocks=[(b['x'],b['y'],b['yaw_rad'],size['length'],size['width']) for b in cfg['layouts'][layout]]
        # Hunter and Evader: blocks of the drawn layout, or of both coin-flip layouts when it is not set (a track on
        # any of them is a block face, never the other robot: the LiDAR tracker cannot tell them apart without the
        # camera). The Evader only uses them to drop tracks; its cover map is event_blocks.
        cfg=json.loads(Path(self.get_parameter('evader_blocks_file').value or share/'config/event_blocks.json').read_text())
        self.hunter_blocks=self.event_blocks or [(b['x'],b['y'],b['yaw_rad'],cfg['block_size_m']['length'],cfg['block_size_m']['width'])
                                                 for blocks in cfg['layouts'].values() for b in blocks]
        seed=int(self.get_parameter('evader_hide_seed').value)
        self.evader_opponent.update(hide_pick=self.get_parameter('evader_hide_pick').value,
                                    hide_seed=seed if seed>=0 else random.SystemRandom().randrange(2**31))
        # evader_profile typical|strong_short|strong_tall = the tested v10 match-day bundle (evader.EVADER_PROFILES)
        # and replaces every evader_* opponent setting above; '' = use them. evader_opponent_tall is NOT in any
        # profile: hiding behind cover still pays against a tall strong robot (EVADER_TUNING_LOG.md v10).
        self.declare_parameter('evader_profile','')
        profile=self.get_parameter('evader_profile').value
        if profile:
            if profile not in EVADER_PROFILES:raise ValueError(f'evader_profile must be one of {sorted(EVADER_PROFILES)} or empty')
            self.evader_opponent=dict(EVADER_PROFILES[profile],hide_seed=self.evader_opponent['hide_seed'])
            self.get_logger().info(f'Evader profile {profile}: {self.evader_opponent}')
        # evader_deploy_speed (m/s): drive to the hide at this speed instead of the default 1.0; 0 = today. Applies with
        # or without evader_profile (match2d hybrid_bench 2026-12-09: 1.5 everywhere +5..+12 points).
        self.declare_parameter('evader_deploy_speed',0.)
        deploy=float(self.get_parameter('evader_deploy_speed').value)
        if deploy>0:self.evader_opponent['deploy_speed']=deploy
        # evader_flee_away_deg (T5): first flee leg within this angle of the Hunter's bearing -> side waypoint first; 0 = off.
        self.declare_parameter('evader_flee_away_deg',0.)
        away=float(self.get_parameter('evader_flee_away_deg').value)
        if away>0:self.evader_opponent['flee_away_deg']=away
        # evader_flee_rollout (m/s, 0 = off): once discovered, choose the escape by simulating the chase
        # (flee_rollout.py); the value = our real top speed in FLEE (the follower's max_speed), so it does not plan
        # with a speed the car does not have.
        self.declare_parameter('evader_flee_rollout',0.)
        rollout=float(self.get_parameter('evader_flee_rollout').value)
        if rollout>0:self.evader_opponent.update(flee_rollout=True,rollout_own_speed=rollout)
        # Event 4 blocks (docs/RULES_CHANGES.md proposal; config/event4_blocks.json): trader_block_layout = a layout name
        # ('proposal'), '' = none known. The Trader keeps its own prestage waypoints and open-loop departure clear of them;
        # Nav2 still finds them with the LiDAR. Validated only in simulation/trader2d so far.
        for key,value in [('trader_block_layout',''),('trader_blocks_file','')]:self.declare_parameter(key,value)
        self.trader_blocks=[]
        if self.get_parameter('trader_block_layout').value:
            cfg=json.loads(Path(self.get_parameter('trader_blocks_file').value or share/'config/event4_blocks.json').read_text())
            size=cfg['block_size_m']
            self.trader_blocks=[(b['x'],b['y'],b['yaw_rad'],size['length'],size['width']) for b in cfg['layouts'][self.get_parameter('trader_block_layout').value]]
        role=self.get_parameter('role').value
        if role=='trader' and self.forward_only:raise ValueError('Forward-only QA is not a validated Trading Post departure policy')
        self.core_factory={'evader':lambda:Evader([(*p['center'],math.atan2(p['outward'][1],p['outward'][0]),p['depth_m'],p['width_m']) if 'outward' in p and 'depth_m' in p else p['center'] for p in posts]+self.event_blocks+[(t['x'],t['y']) for t in getattr(self,'input',{}).get('tracks',[]) if t.get('grey_block',False) and all(math.hypot(t['x']-b[0],t['y']-b[1])>.6 for b in self.event_blocks)],align_radius=turning_radius(geometry) if self.forward_only or self.align_deployment else None,straight_approach=self.forward_only,blocks=self.hunter_blocks,**self.evader_opponent),
                   'hunter':lambda:Hunter(length=self.own_size[0],width=self.own_size[1],feedback_rate_hz=geometry['telemetry_rate_hz'],covers=posts,blocks=self.hunter_blocks),
                   'trader':lambda:TradingPost((0,0),posts,geometry['wheelbase_m'],geometry['track_width_m'],departure_policy=self.departure_policy,obstacles=self.trader_blocks,
                                               prestage_heading_rad=PRESTAGE_HEADING_SIMPLE_RAD if self.get_parameter('controller').value=='simple' else PRESTAGE_HEADING_RAD)}[role]
        if role=='evader':
            # Evader arrival only after the car has been at rest this long (s): the referee's stationary minute
            # starts at HIDE, and the car still rocks from the stop pulse (CoppeliaSim C2 2026-12-08 seed 1).
            self.declare_parameter('evader_arrive_still_s',.4)
            build=self.core_factory
            def settled():
                core=build();core.arrive_still_s=float(self.get_parameter('evader_arrive_still_s').value);return core
            self.core_factory=settled
        self.core=self.core_factory()
        if role=='evader':
            hx,hy=self.core.hide
            face=math.atan2(hy,hx)+(math.pi if self.core.scan_turn_rad>0 and not self.forward_only else 0.)
            self.get_logger().info(f'Evader hide ({hx:.2f}, {hy:.2f}) m [{self.core.hide_pick}, seed {self.core.hide_seed}]; '
                                   f'place the car at the origin facing {math.degrees(math.atan2(math.sin(face),math.cos(face))):.0f} deg '
                                   f'(0 = +x east, 90 = +y north)')
        self.role=role;self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.action=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.map_client=self.create_client(LoadMap,'map_server/load_map')
        self.command=self.create_publisher(TwistStamped,'/cmd_vel',10)
        self.steer_mode=self.create_publisher(String,'/drive/steer_mode',10)
        self.status=self.create_publisher(String,'/simulation/game_status',10)
        self.beep=self.create_publisher(String,'/simulation/beep',10)
        self.limits=self.create_publisher(SpeedLimit,'/speed_limit',10)
        selector_qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.checker=self.create_publisher(String,'/goal_checker_selector',selector_qos)
        self.planner=None
        if role=='trader' and self.get_parameter('use_sim_time').value:
            self.planner=self.create_publisher(String,'/planner_selector',selector_qos)
        self.motion=None
        self.nav_command=None;self.input={};self.input_wall=-math.inf;self.start_time=None
        self.map=None;self.map_wall=-math.inf;self.geofence=None;self.map_future=None;self.pending_fence=None
        self.goal_handle=None;self.goal_future=None;self.goal_result_future=None;self.goal_key=None;self.cancel_future=None
        self.last_goal_time=-math.inf;self.core_started=False;self.finished=False
        self.create_subscription(String,'/simulation/game_observations',self.observe,10)
        self.create_subscription(TwistStamped,'/nav2/cmd_vel',self.nav,10)
        if self.allow_crab_nav:self.create_subscription(String,'drive/status',self.drive_status,10)
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',self.costmap,10)
        self.create_subscription(Odometry,'/odometry/filtered',self.odometry,10)
        # Wall leases must release throttle even when a simulation clock stalls.
        self.create_timer(1/25,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def observe(self,msg):
        try:
            data=json.loads(msg.data,parse_constant=lambda s:(_ for _ in ()).throw(ValueError(s)))
            if not isinstance(data,dict):raise ValueError('observations must be object')
            if 'start' in data and type(data['start']) is not bool:raise ValueError('start must be boolean')
            self.input=data;self.input_wall=time.monotonic()
            if data.get('start') is False and self.start_time is not None:self.reset_mission()
            if data.get('start') and self.start_time is None:
                clock=self.get_clock().now().nanoseconds*1e-9
                start=data.get('referee_start_s',clock)
                if type(start) not in (int,float) or not math.isfinite(start) or not 0<=start<=clock+.05:raise ValueError('invalid source referee timestamp')
                self.core=self.core_factory()
                self.start_time=float(start)
        except (ValueError,TypeError) as exc:self.get_logger().error(str(exc))

    def nav(self,msg):self.nav_command=(time.monotonic(),msg)
    def drive_status(self,msg):
        try:self.crab_lock=crab_lock_rad(json.loads(msg.data))
        except (ValueError,AttributeError):pass
    def nav_allowed(self,msg):
        return (all(math.isfinite(value) for value in (msg.twist.linear.x,msg.twist.linear.y,msg.twist.angular.z))
                and (abs(msg.twist.linear.y)<1e-8 or crab_ok(self.allow_crab_nav,msg.twist.linear.x,msg.twist.linear.y,self.crab_lock))
                and (not self.forward_only or msg.twist.linear.x>=0.))
    def costmap(self,msg):self.map=msg;self.map_wall=time.monotonic()
    def odometry(self,msg):self.motion=(time.monotonic(),msg.twist.twist.linear.x,msg.twist.twist.angular.z)

    def los(self,a,b):
        grid=self.map
        if not grid or grid.header.frame_id!='map' or time.monotonic()-self.map_wall>.5:return False
        # Costmap origin rotation is normally zero; reject rather than misindex.
        if abs(grid.info.origin.orientation.z)>1e-6:return False
        length=math.dist(a[:2],b[:2]);n=max(1,math.ceil(length/(grid.info.resolution/2)))
        # Ignore occupied cells belonging to the two endpoint footprints.
        # A LiDAR return on a body's surface marks its whole cell, which can
        # reach one cell diagonal beyond the rectangle; without this margin
        # the target's own outline occludes it (hunter_01 seed 20261201).
        target=min(self.input.get('tracks',[]),key=lambda t:math.hypot(t['x']-b[0],t['y']-b[1]),default=None)
        footprints=[(a[0],a[1],a[2],*self.own_size)]
        if target:footprints.append((target['x'],target['y'],target.get('yaw',0),target.get('length',.4),target.get('width',.25)))
        margin=grid.info.resolution*math.sqrt(2)
        for i in range(n+1):
            f=i/n;x=a[0]+(b[0]-a[0])*f;y=a[1]+(b[1]-a[1])*f
            col=math.floor((x-grid.info.origin.position.x)/grid.info.resolution)
            row=math.floor((y-grid.info.origin.position.y)/grid.info.resolution)
            if not (0<=col<grid.info.width and 0<=row<grid.info.height):return False
            cost=grid.data[row*grid.info.width+col]
            # Inflation cost alone does not occlude sight; unknown space does.
            endpoint=False
            for px,py,yaw,length,width in footprints:
                dx,dy=x-px,y-py;c,s=math.cos(yaw),math.sin(yaw)
                if abs(c*dx+s*dy)<=length/2+margin and abs(-s*dx+c*dy)<=width/2+margin:endpoint=True
            # Nav2 1.5.2 publishes inscribed inflation as 99 and lethal as 100.
            if not endpoint and (cost<0 or cost>=100):return False
        return True

    def zero(self):
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id='base_link'
        self.command.publish(msg)

    def cancel(self):
        if self.goal_handle and self.cancel_future is None:self.cancel_future=self.goal_handle.cancel_goal_async()
        if self.cancel_future and self.cancel_future.done():
            self.goal_handle=None;self.cancel_future=None;self.goal_result_future=None;self.goal_key=None;self.nav_command=None

    def reset_mission(self):
        self.cancel();self.zero();self.core=self.core_factory()
        self.start_time=None;self.core_started=False;self.finished=False
        self.last_goal_time=-math.inf;self.goal_key=None;self.nav_command=None;self.geofence=None

    def update_goal(self):
        if self.goal_future and self.goal_future.done():
            future=self.goal_future;self.goal_future=None;self.nav_command=None
            try:handle=future.result()
            except Exception as exc:
                self.get_logger().error('Goal response failed: '+str(exc));handle=None
            if handle and handle.accepted:
                self.goal_handle=handle;self.goal_result_future=handle.get_result_async()
            else:self.goal_handle=None;self.goal_key=None
        if self.goal_result_future and self.goal_result_future.done():
            if self.goal_future is not None:
                # The goal being preempted ended (aborted) before its replacement
                # was accepted: keep driving on the last command, wait for the new one.
                self.goal_result_future=None;return
            try:
                result=self.goal_result_future.result()
                if result.status!=4:self.get_logger().warning('Navigation ended with status '+str(result.status))
            except Exception as exc:self.get_logger().error('Goal result failed: '+str(exc))
            self.goal_handle=None;self.goal_result_future=None;self.goal_key=None;self.nav_command=None
            self.zero()

    def load_fence(self,on):
        if self.map_future:
            if not self.map_future.done():return False
            future=self.map_future;self.map_future=None
            try:result=future.result()
            except Exception as exc:
                self.pending_fence=None;self.get_logger().error('Game map load failed: '+str(exc));return False
            if result.result!=0:self.pending_fence=None;self.get_logger().error('Game map load failed');return False
            self.geofence=self.pending_fence;self.pending_fence=None
            return self.geofence==on
        if self.geofence==on:return True
        filename=self.get_parameter('geofence_map_file' if on else 'exit_map_file').value
        if not filename or not self.map_client.service_is_ready():return False
        request=LoadMap.Request();request.map_url=filename;self.map_future=self.map_client.call_async(request);self.pending_fence=on
        return False

    def tick(self):
        self.steer_mode.publish(String(data='4ws'))
        self.update_goal()
        if self.finished:
            self.cancel();self.zero();return
        if self.start_time is None:self.cancel();self.zero();return
        # Referee/perception heartbeat loss stops both Nav2 forwarding and docking.
        if time.monotonic()-self.input_wall>.3:self.cancel();self.zero();return
        if self.motion is None or time.monotonic()-self.motion[0]>.3:self.cancel();self.zero();return
        try:
            transform=self.tf.lookup_transform('map','base_link',Time())
            if abs(self.get_clock().now().nanoseconds*1e-9-(transform.header.stamp.sec+transform.header.stamp.nanosec*1e-9))>.3:raise ValueError('stale pose')
            q=transform.transform.rotation;t=transform.transform.translation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            pose=(t.x,t.y,yaw)
            if not all(math.isfinite(v) for v in pose):raise ValueError('invalid pose')
            if not self.core_started:
                if self.role=='trader':self.core.estimate,self.core.order=plan_posts(pose,list(self.core.posts.values()),self.core.speed)
                self.core_started=True
            now=self.get_clock().now().nanoseconds*1e-9-self.start_time
            tracks=[Track(**t) for t in self.input.get('tracks',[])]
            for track in tracks:
                if not all(math.isfinite(v) for v in (track.x,track.y,track.vx,track.vy,track.seen)):raise ValueError('invalid track')
            obs=Observation(now,pose,tracks,set(self.input.get('occupied_posts',[])),self.input.get('tags',{}),
                            float(self.input.get('blocked_for',0)),bool(self.input.get('hit_confirmed',False)),self.los,self.motion[1],self.motion[2],
                            rear_robot_m=rear_input(self.input.get('rear_robot_m')))
            decision=self.core.tick(obs)
            if decision is None:raise ValueError('event state produced no decision')
        except Exception as exc:
            self.cancel();self.zero();self.get_logger().warning(str(exc));return
        if not self.load_fence(decision.geofence):self.cancel();self.zero();return
        self.status.publish(String(data=json.dumps(dict(state=decision.state,result=decision.result,
                           goal=decision.goal,elapsed_s=now,visited=sorted(getattr(self.core,'visited',[])),
                           attempted=sorted(getattr(self.core,'attempted',[])),shots=len(getattr(self.core,'shots',[])),
                           departure_policy=self.departure_policy if self.role=='trader' else None,
                           # Evader: why HIDE ended and the last Hunter track it believed (time, x, y), so the
                           # CoppeliaSim trace shows what it saw (C2 2026-12-08 had to infer block-face phantoms).
                           flee_reason=getattr(self.core,'flee_reason',None) if self.role=='evader' else None,
                           hunter_seen=getattr(self.core,'last_hunter',None) if self.role=='evader' else None))))
        if decision.state=='DONE':self.finished=True
        if decision.beep_s:self.beep.publish(String(data=json.dumps(dict(duration_s=decision.beep_s,event_time=now))))
        speed=decision.speed_limit or 1.0
        self.limits.publish(SpeedLimit(percentage=False,speed_limit=speed))
        self.checker.publish(String(data=decision.goal_checker))
        if decision.goal:
            if self.planner is not None:
                planner_id='DockApproach' if decision.goal_checker=='staging_goal_checker' else 'GridBased'
                self.planner.publish(String(data=planner_id))
            if decision.geofence and not inside(decision.goal):self.cancel();self.zero();return
            key=tuple(round(v,2) for v in decision.goal)
            if self.goal_key!=key and now-self.last_goal_time>=1.:
                # Opt-in (core.preempt_goals, Hunter): replace the active goal
                # without cancel+stop; Nav2 preempts it, so a chase does not
                # sit ~1 s at zero per goal change. Other cores keep cancel+zero.
                preempt=bool(getattr(self.core,'preempt_goals',False) and self.goal_handle
                             and self.cancel_future is None and self.goal_future is None)
                if not preempt:
                    self.cancel();self.zero()
                    if self.goal_handle or self.cancel_future or self.goal_future:return
                if not self.action.server_is_ready():return
                goal=NavigateToPose.Goal();goal.pose=PoseStamped();goal.pose.header.frame_id='map';goal.pose.header.stamp=self.get_clock().now().to_msg()
                goal.pose.pose.position.x,goal.pose.pose.position.y=decision.goal[:2]
                goal.pose.pose.orientation.z=math.sin(decision.goal[2]/2);goal.pose.pose.orientation.w=math.cos(decision.goal[2]/2)
                self.goal_future=self.action.send_goal_async(goal);self.goal_key=key;self.last_goal_time=now
            if self.nav_command and self.goal_handle:
                received,msg=self.nav_command
                stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
                clock=self.get_clock().now().nanoseconds*1e-9
                if time.monotonic()-received<.2 and 0<=clock-stamp<.2 and self.nav_allowed(msg):self.command.publish(msg);return
            self.zero();return
        self.cancel()
        if self.goal_handle or self.goal_future or self.cancel_future:self.zero();return
        vx,wz=decision.velocity or (0.,0.)
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id='base_link'
        msg.twist.linear.x=vx;msg.twist.angular.z=wz;self.command.publish(msg)


def main():
    if os.environ.get('ROS_DISTRO')!='lyrical':raise RuntimeError('Lyrical required; no Jazzy fallback')
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=EventNode();node.shutdown_requested=False
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:setattr(node,'shutdown_requested',True))
    try:
        while rclpy.ok() and not node.shutdown_requested:rclpy.spin_once(node,timeout_sec=.05)
    finally:
        if rclpy.ok():node.finished=True;node.cancel();node.zero()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
