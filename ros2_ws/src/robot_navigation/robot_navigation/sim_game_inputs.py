"""Explicit simulation fixtures and independent geometry referee.

Only launched by the simulation match harness. Oracle tags are labelled fixtures,
not camera detections. Tracker mode consumes the real robot_perception contract.
"""
from dataclasses import asdict
import json
import math
from pathlib import Path
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from ament_index_python.packages import get_package_share_directory
from robot_description.geometry import load_geometry,load_mount
from .events import Track,TradingPost,corners,wrap,BOUND
from .parameters import render
from .game_inputs import tracker_tracks
from .friday_referee import FridayReferee
from .simulation_fixtures import keyframe_track,oracle_track,oracle_tags,shot_geometry,oracle_detectable,post_rectangles


class SimulationGameInputs(Node):
    def __init__(self):
        super().__init__('simulation_game_inputs')
        if not self.get_parameter('use_sim_time').value:raise RuntimeError('Simulation fixtures require use_sim_time=true')
        for key,value in [('scenario_file',''),('geometry_file',''),('lidar_mount_file',''),('posts_file',''),('camera_geometry_file',''),('perception_mode','oracle'),('car_blocked_for',False)]:self.declare_parameter(key,value)
        get=lambda name:self.get_parameter(name).value
        self.scenario=json.loads(Path(get('scenario_file')).read_text());self.role=self.scenario['role']
        self.occluders=[corners((c['x'],c['y'],c['yaw']),c['length_m'],c['width_m']) for c in self.scenario.get('covers',[])]
        self.geometry=load_geometry(get('geometry_file'));self.mount=load_mount(get('lidar_mount_file'))
        self.posts=json.loads(Path(get('posts_file')).read_text());camera=json.loads(Path(get('camera_geometry_file')).read_text())
        self.post_occluders=[r for post in self.posts for r in post_rectangles(post)]
        self.fov=math.radians(camera['horizontal_fov_deg_estimate'])
        share=Path(get_package_share_directory('robot_navigation'));cad=Path(get_package_share_directory('robot_description'))/'meshes/cad_manifest.json'
        parameters=render((share/'config/nav2_initial.yaml').read_text(),self.geometry,json.loads(cad.read_text()))
        footprint=json.loads(parameters['local_costmap']['local_costmap']['ros__parameters']['footprint'])
        self.own_size=(2*max(abs(p[0]) for p in footprint),2*max(abs(p[1]) for p in footprint))
        self.friday=self.new_friday_referee()
        self.opponent_state=None;self.speed=0.
        self.trade_rule=TradingPost((0,0),self.posts,self.geometry['wheelbase_m'],self.geometry['track_width_m'])
        self.mode=get('perception_mode')
        if self.mode not in ('oracle','tracker'):raise ValueError('perception_mode must be oracle or tracker')
        self.pose=None;self.pose_time=0.;self.pose_wall=-math.inf;self.front_range=None;self.scan_time=-math.inf
        self.tracker=None;self.tracker_wall=-math.inf;self.ref_start=None;self.freeze_time=None;self.hit=False;self.beep_records=[];self.pending=[]
        self.visited=set();self.contacts=0;self.status={};self.exit_authorized=False;self.out_of_bounds=False;self.opponent_shot=False;self.opponent_move_at=None
        self.observations=self.create_publisher(String,'/simulation/game_observations',10)
        self.referee=self.create_publisher(String,'/simulation/referee',10)
        self.report=self.create_publisher(String,'/simulation/referee_status',10)
        self.create_subscription(Odometry,'/odometry/filtered',self.odom,10)
        self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(String,'/perception/tracks',self.tracks,10)
        self.create_subscription(String,'/simulation/game_status',self.game_status,10)
        self.create_subscription(String,'/simulation/beep',self.beep,10)
        if self.friday:self.create_subscription(String,'/simulation/opponent_state',self.native_opponent,10)
        self.create_subscription(String,'/simulation/contacts',lambda m:setattr(self,'contacts',json.loads(m.data)['collision_steps']),10)
        # car_blocked_for (2026-12-09, E4N with the bridge's base_node reflex): blocked_for exactly as the car's game_adapter
        # computes it (robot_bringup.game_core: drive/status safety_stop held continuously, or a goal_follower no-progress
        # abort), so the Trader re-orders after 5 s blocked as on the car. Off = 0 (as before).
        self.blocked=None
        if get('car_blocked_for'):
            from robot_bringup.game_core import GameCore
            self.blocked=GameCore([])
            self.create_subscription(String,'drive/status',lambda m:self.blocked_status(m,self.blocked.set_drive_status),10)
            self.create_subscription(String,'goal_follower/status',lambda m:self.blocked_status(m,self.blocked.set_follower_status),10)
        self.create_service(Trigger,'/game/start',self.start)
        self.create_service(Trigger,'/game/reset',self.reset)
        self.create_timer(.04,self.tick)

    def now(self):return self.get_clock().now().nanoseconds*1e-9

    def new_friday_referee(self):
        if self.scenario.get('rules')=='event3_friday':
            return FridayReferee(self.role,self.own_size,self.scenario['opponent'],self.posts,self.occluders)
        return None

    def odom(self,msg):
        q=msg.pose.pose.orientation;p=msg.pose.pose.position
        self.pose=(p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        self.pose_time=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9;self.pose_wall=time.monotonic()
        self.speed=math.hypot(msg.twist.twist.linear.x,msg.twist.twist.linear.y)

    def scan(self,msg):
        values=[]
        for i,value in enumerate(msg.ranges):
            angle=msg.angle_min+i*msg.angle_increment
            bearing=self.mount['resolved_yaw_rad']+(-angle if self.mount['upside_down'] else angle)
            if abs(wrap(bearing))<.03 and math.isfinite(value) and value>=msg.range_min:values.append(value)
        self.front_range=min(values) if values else None
        self.scan_time=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    def tracks(self,msg):self.tracker=json.loads(msg.data);self.tracker_wall=time.monotonic()

    def native_opponent(self,msg):
        self.opponent_state=json.loads(msg.data)

    def current_opponent_state(self):
        state=self.opponent_state
        if state and abs(state['time']-self.pose_time)<=.16:
            return state
        return None

    def game_status(self,msg):
        self.status=json.loads(msg.data)
        if self.role=='trader' and self.status.get('state')=='EXIT':self.exit_authorized=True

    def blocked_status(self,msg,setter):
        try:setter(self.now(),json.loads(msg.data))
        except (ValueError,AttributeError):pass

    def start(self,request,response):
        if self.pose is None or time.monotonic()-self.pose_wall>.3:
            response.success=False;response.message='Waiting for fresh simulation pose';return response
        if self.ref_start is None:self.ref_start=self.now()
        response.success=True;response.message='Explicit simulation referee start';return response

    def reset(self,request,response):
        self.ref_start=None;self.freeze_time=None;self.hit=False;self.pending=[];self.beep_records=[];self.visited=set();self.exit_authorized=False;self.out_of_bounds=False;self.opponent_shot=False;self.opponent_move_at=None
        self.friday=self.new_friday_referee();self.opponent_state=None;self.status={}
        if self.blocked is not None:self.blocked.reset()
        self.referee.publish(String(data=json.dumps(dict(active=False))))
        response.success=True;response.message='Simulation referee reset';return response

    def opponent(self):
        cfg=self.scenario.get('opponent')
        if self.friday:
            state=self.current_opponent_state()
            if state and state['active'] and self.ref_start is not None:
                return Track(cfg['id'],state['x'],state['y'],vx=state['vx'],vy=state['vy'],
                             seen=state['time']-self.ref_start,yaw=state['yaw'],length=cfg['length_m'],
                             width=cfg['width_m'],moving_for=state.get('moving_for',0.))
            return None
        if cfg and self.opponent_move_at is not None:cfg=dict(cfg,move_at_s=self.opponent_move_at)
        stamp=min(self.pose_time,self.freeze_time) if self.freeze_time is not None else self.pose_time
        target=oracle_track(stamp-self.ref_start,cfg) if cfg and self.ref_start is not None else None
        if target and self.freeze_time is not None and self.pose_time>=self.freeze_time:target.vx=0.;target.vy=0.;target.moving_for=0.
        return target

    def beep(self,msg):
        if self.ref_start is None or self.pose is None or time.monotonic()-self.pose_wall>.3:return
        duration=float(json.loads(msg.data)['duration_s']);elapsed=self.now()-self.ref_start
        if self.friday:
            if self.role=='hunter' and math.isfinite(duration) and duration>0:
                self.friday.beep(elapsed,duration,self.pose,self.current_opponent_state())
            return
        record=dict(elapsed_s=elapsed,duration_s=duration,role=self.role,valid=False)
        if self.role=='hunter':
            target=self.opponent()
            if target:
                record.update(shot_geometry(self.pose,(*target.xy,target.yaw),self.own_size,(target.length,target.width),self.posts,self.occluders))
                record['valid']=duration>=.5 and record['within_rule_range'] and record['line_of_sight']
                if record['valid']:self.pending.append(dict(kind='hit',until=self.now()+duration))
        elif self.role=='trader':
            inside=[p for p in self.posts if self.trade_rule.wheels_inside(self.pose,p)]
            if len(inside)==1 and duration>=.5:
                record['post']=inside[0]['id'];record['valid']=True
                self.pending.append(dict(kind='trade',until=self.now()+duration,post=inside[0],valid=True,contacts=self.contacts,record=record))
        self.beep_records.append(record)

    def resolve_beeps(self,now):
        for pending in self.pending[:]:
            if pending['kind']=='trade':pending['valid'] &= self.trade_rule.wheels_inside(self.pose,pending['post']) and self.contacts==pending['contacts']
            if now>=pending['until']:
                if pending['kind']=='hit':self.hit=True
                elif pending['valid']:self.visited.add(pending['post']['id'])
                if pending['kind']=='trade':pending['record'].update(valid=pending['valid'],completed=True)
                self.pending.remove(pending)

    def tick(self):
        now=self.now();started=self.ref_start is not None
        data=dict(start=started,referee_start_s=self.ref_start,tracks=[],tags={},occupied_posts=[],blocked_for=self.blocked.blocked_for(now) if self.blocked is not None and started else 0.,hit_confirmed=self.hit)
        target=self.opponent()
        if started and self.pose is not None and time.monotonic()-self.pose_wall<.3:
            elapsed=now-self.ref_start
            if self.mode=='oracle':
                # Opt-in (scenario oracle_detection_range_m): a hidden Evader is only
                # reported once in range with a clear line past the covers, so the
                # Hunter's search actually runs. Unset keeps the omniscient oracle.
                blockers=self.occluders+(self.post_occluders if self.scenario.get('oracle_posts_occlude') else [])
                if target and oracle_detectable(self.pose,target.xy,self.scenario.get('oracle_detection_range_m'),blockers):
                    data['tracks'].append(asdict(target))
                # Scripted Event 4 traders: reported within LiDAR range with a clear line (blocks and the 8 in post
                # walls hide them from our 7.4 in scan plane).
                stamp=min(self.pose_time,self.freeze_time) if self.freeze_time is not None else self.pose_time
                for cfg in self.scenario.get('traders',[]):
                    other=keyframe_track(stamp-self.ref_start,cfg)
                    if other and oracle_detectable(self.pose,other.xy,self.scenario.get('trader_detection_range_m',12.),self.occluders+self.post_occluders):
                        data['tracks'].append(asdict(other))
                for i,cover in enumerate(self.scenario.get('covers',[])):
                    data['tracks'].append(dict(id='cover_'+str(i),x=cover['x'],y=cover['y'],yaw=cover['yaw'],length=cover['length_m'],width=cover['width_m'],seen=elapsed,grey_block=True))
            elif self.tracker and self.tracker.get('frame')=='map' and time.monotonic()-self.tracker_wall<.3:
                data['tracks']=tracker_tracks(self.tracker,self.ref_start)
            data['occupied_posts']=[p['id'] for p in self.posts if any(not t.get('known_post',False) and math.hypot(t['x']-p['opening'][0],t['y']-p['opening'][1])<.45 for t in data['tracks'])]
            scan=self.front_range if 0<=now-self.scan_time<.2 else None
            data['tags']=oracle_tags(self.pose,elapsed,self.posts,nose_offset=self.own_size[0]/2,lidar_x=self.mount['x_m'],hfov_rad=self.fov,max_range_m=self.scenario.get('tag_fixture_range_m',1.5),front_range=scan)
            cfg=self.scenario.get('opponent') or {};sense=cfg.get('flee_when_hunter_within_m')
            if (sense and self.role=='hunter' and self.opponent_move_at is None and target and elapsed>=63
                    and not (target.vx or target.vy) and math.hypot(self.pose[0]-target.x,self.pose[1]-target.y)<=sense):
                # Reactive scripted Evader: it bolts once our Hunter is within its sensing
                # range (opponent.lua gets the same time through the referee authority).
                self.opponent_move_at=min(cfg['move_at_s'],elapsed+cfg.get('flee_reaction_s',.5))
            if self.friday:
                self.friday.tick(elapsed,self.pose,self.speed,self.status.get('state'),self.current_opponent_state())
                self.hit=self.friday.valid_hit
                self.out_of_bounds=self.friday.out_of_bounds
            else:
                self.resolve_beeps(now)
                if self.role=='evader' and target and not self.opponent_shot and elapsed>=63:
                    geometry=shot_geometry(self.pose,(*target.xy,target.yaw),self.own_size,(target.length,target.width),self.posts,self.occluders)
                    if geometry['within_rule_range'] and geometry['line_of_sight']:
                        self.pending.append(dict(kind='hit',until=now+.5));self.opponent_shot=True
                wheel_centers=corners(self.pose,self.geometry['wheelbase_m'],self.geometry['track_width_m'])
                crossed=any(max(abs(x),abs(y))>BOUND+self.geometry['wheel_radius_m'] for x,y in wheel_centers)
                if crossed and not self.exit_authorized:self.out_of_bounds=True
            data['hit_confirmed']=self.hit
        terminal=self.friday.result if self.friday else self.hit or self.status.get('state')=='DONE'
        if started and terminal and self.freeze_time is None:self.freeze_time=now
        authority=dict(active=started,start_s=self.ref_start or 0.)
        if self.freeze_time is not None:authority['stop_s']=self.freeze_time
        if self.opponent_move_at is not None:authority['opponent_move_at_s']=self.opponent_move_at
        self.referee.publish(String(data=json.dumps(authority)))
        self.observations.publish(String(data=json.dumps(data)))
        report=dict(referee_start_s=self.ref_start,elapsed_s=now-self.ref_start if started else 0.,perception_mode=self.mode,tag_source='geometry fixture gated by front LiDAR, not image detection',
                    valid_hit=self.hit,referee_visited=sorted(self.visited),beeps=self.beep_records,opponent_move_at_s=self.opponent_move_at,collision_steps=self.contacts,out_of_bounds=self.out_of_bounds,core=self.status)
        if self.friday:
            violation=self.friday.stationary_minute_violation_at_s
            report.update(opponent=self.current_opponent_state(),referee_result=self.friday.result,
                          beeps=self.friday.beeps,time_to_hide_s=self.friday.hide_s,
                          first_discovery_s=self.friday.first_discovery_s,
                          evader_displacement_from_hide_m=self.friday.evader_displacement_from_hide_m,
                          evader_speed_mps=self.friday.evader_speed_mps,
                          stationary_minute_violation=violation is not None,
                          stationary_minute_violation_at_s=violation)
        self.report.publish(String(data=json.dumps(report)))


def main():
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=SimulationGameInputs();node.shutdown_requested=False
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:setattr(node,'shutdown_requested',True))
    try:
        while rclpy.ok() and not node.shutdown_requested:rclpy.spin_once(node,timeout_sec=.05)
    finally:
        if rclpy.ok():node.referee.publish(String(data='{"active":false}'))
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
