"""Event 4 Trading Post strategy core. See event_common.py for shared types and geometry."""
from itertools import permutations
import math

from .event_common import BOUND, Decision, corners, distance, exterior_gap, inside, wrap


def nearest_exit(p):
    candidates=[(BOUND+.3,p[1],0.),(-BOUND-.3,p[1],math.pi),
                (p[0],BOUND+.3,math.pi/2),(p[0],-BOUND-.3,-math.pi/2)]
    return min(candidates,key=lambda q:distance(p,q))


def plan_posts(base,posts,speed=1.,dock_seconds=9.):
    """Evaluate all 24 orders, including staging approaches and final exit."""
    if speed<=0:raise ValueError('speed must be positive')
    choices=[]
    for order in permutations(posts):
        travel=0.;previous=base
        for post in order:
            travel+=distance(previous,post['staging'])+.8+.25
            previous=post['staging']
        travel+=distance(previous,nearest_exit(previous))
        choices.append((travel/speed+len(order)*dock_seconds,[p['id'] for p in order]))
    return min(choices) if choices else (0.,[])


class TradingPost:
    def __init__(self,base,posts,wheelbase=.225,track=.195,speed=1.,time_limit=None,missed_penalty=None,departure_policy=None):
        self.posts={p['id']:p for p in posts};self.estimate,self.order=plan_posts(base,posts,speed)
        self.wheelbase=wheelbase;self.track=track;self.speed=speed
        self.state='GO_TO_POST';self.visited=set();self.attempted=set();self.undock_start=None
        self.time_limit=time_limit;self.missed_penalty=missed_penalty;self.trade_until=None
        self.skipped=set()
        self.departure_policy=departure_policy;self.stop_since=None;self.departure_turn_start=None;self.departure_direction=1
        self.departure_destination=None;self.departure_pull_start=None
        # Organizer values stay unset by default; never invent a missed-post penalty.
        while time_limit is not None and missed_penalty is not None and self.estimate>time_limit and len(self.order)>1:
            alternatives=[]
            for pid in self.order:
                cost,order=plan_posts(base,[self.posts[p] for p in self.order if p!=pid],speed)
                alternatives.append((cost,pid,order))
            cost,pid,order=min(alternatives)
            if self.estimate-cost<=missed_penalty:break
            self.skipped.add(pid);self.order=order;self.estimate=cost

    def wheels_inside(self,pose,post):
        wheels=corners(pose,self.wheelbase,self.track);nx,ny=post['outward'];ox,oy=post['opening']
        count=0
        for x,y in wheels:
            depth=-((x-ox)*nx+(y-oy)*ny);side=-(x-ox)*ny+(y-oy)*nx
            if 0<depth<post['pocket_depth_m'] and abs(side)<post['pocket_width_m']/2:count+=1
        return count>=2

    def tick(self,o):
        if self.time_limit is not None and o.now>=self.time_limit:
            return Decision('DONE',velocity=(0.,0.),result='heat_timeout')
        if self.state!='EXIT' and not inside(o.pose,0):
            return Decision('DONE',velocity=(0.,0.),result='premature_exit')
        if not self.order:self.state='EXIT'
        if self.state=='EXIT':
            # Event rule: one wheel crosses the boundary, not centre of chassis.
            wheels=corners(o.pose,self.wheelbase,self.track)
            if any(max(abs(x),abs(y))>BOUND for x,y in wheels):
                score=o.now+((len(self.posts)-len(self.visited))*self.missed_penalty if self.missed_penalty is not None else 0)
                return Decision('DONE',velocity=(0.,0.),geofence=False,
                                result=f'exited; visited={len(self.visited)}; score={score if self.missed_penalty is not None else "pending_penalty"}')
            return Decision('EXIT',goal=nearest_exit(o.pose),geofence=False,speed_limit=self.speed)
        pid=self.order[0];post=self.posts[pid];nx,ny=post['outward'];ox,oy=post['opening']
        occupied=pid in o.occupied_posts
        tag=o.tags.get(pid)
        tag_ready=bool(tag and 0<=o.now-tag['seen']<.3 and tag.get('lidar_clear',False))
        stopped=abs(o.linear_speed_mps)<.03 and abs(o.angular_speed_rps)<.05
        at_stage=distance(o.pose,post['staging'])
        # Tunable capture corridor. Leave enough forward travel to remove the
        # measured offset before the original, tighter pocket-entry gate.
        capture=(tag_ready and at_stage<.4 and .74<=tag['back_wall_distance_m']<=1.25
                 and abs(tag['lateral_m'])<=min(.16,.32*(tag['back_wall_distance_m']-.35))
                 and abs(tag['yaw_error_rad'])<=.18)
        if self.state in ('GO_TO_POST','STAGE_STOP'):
            if (occupied or o.blocked_for>5) and len(self.order)>1:
                self.state='GO_TO_POST';self.order.append(self.order.pop(0));return Decision('REORDER',velocity=(0.,0.))
            if occupied:
                # Keep a 0.3 m gap to the observed robot (adapter supplies tracks).
                near=min((exterior_gap(corners(o.pose,.4,.3),corners((*t.xy,t.yaw),t.length,t.width)) for t in o.tracks),default=math.inf)
                if near<=.35:
                    self.attempted.add(pid);self.order.pop(0)
                    return Decision('ATTEMPTED',velocity=(0.,0.),beep_s=.5,result='blocked_attempt_not_trade')
            if not occupied and capture and abs(o.linear_speed_mps)<=.23 and abs(o.angular_speed_rps)<=.4:
                if self.state!='STAGE_STOP' or not stopped:
                    self.state='STAGE_STOP'
                    return Decision('STAGE_STOP',velocity=(0.,0.))
                self.state='DOCK'
            elif self.state=='STAGE_STOP' and not tag_ready and not occupied:
                return Decision('STAGE_STOP',velocity=(0.,0.))
            elif not occupied and at_stage<.12 and abs(wrap(o.pose[2]-post['yaw']))<.06 and stopped:
                self.state='DOCK'
            else:
                self.state='GO_TO_POST'
                return Decision(self.state,goal=tuple(post['staging']),speed_limit=.2 if occupied or at_stage<.5 else self.speed,goal_checker='staging_goal_checker')
        if self.state=='DOCK':
            if not tag_ready:
                return Decision('DOCK_WAIT_PERCEPTION',velocity=(0.,0.))
            if self.wheels_inside(o.pose,post) and .03<=tag['back_wall_distance_m']<=.07:
                self.trade_until=o.now+.5;self.state='BEEP'
                return Decision('BEEP',velocity=(0.,0.),beep_s=.5)
            outer=tag['back_wall_distance_m']>.35
            if abs(tag['lateral_m'])>(.17 if outer else .04) or abs(tag['yaw_error_rad'])>(.60 if outer else .12):
                # Re-stage via Nav2 instead of trying an impossible stationary turn.
                self.state='GO_TO_POST';return Decision('REALIGN',goal=tuple(post['staging']),goal_checker='staging_goal_checker')
            if tag['back_wall_distance_m']<=.03:return Decision('DOCK_TOO_CLOSE',velocity=(0.,0.))
            # Initial curvature of a cubic that meets the centreline tangentially.
            # The lookahead floor keeps steering finite near the back wall.
            lookahead=max(.16,tag['back_wall_distance_m']-.30)
            curvature=6*tag['lateral_m']/lookahead**2+4*math.sin(tag['yaw_error_rad'])/lookahead
            return Decision('DOCK',velocity=(.08,max(-.19,min(.19,.08*curvature))))
        if self.state=='BEEP':
            if not self.wheels_inside(o.pose,post):
                self.state='DOCK';return Decision('TRADE_INVALID',velocity=(0.,0.))
            if o.now<self.trade_until:return Decision('BEEP',velocity=(0.,0.))
            # Count only while wheels remain physically inside throughout the beep.
            if not self.wheels_inside(o.pose,post):
                self.state='DOCK';return Decision('TRADE_INVALID',velocity=(0.,0.))
            self.visited.add(pid);self.undock_start=o.pose;self.state='UNDOCK'
        if self.state=='UNDOCK':
            # Signed projection prevents sideways drift counting as reverse travel.
            reversed_m=(o.pose[0]-self.undock_start[0])*nx+(o.pose[1]-self.undock_start[1])*ny
            # Live 0.245 m feedback cutoff travelled 0.252 m after delivery/coast.
            # Reserve 15 mm for 20/25 Hz pose/command delay and physical coast.
            cutoff=self.departure_policy['reverse_cutoff_m'] if self.departure_policy else .235
            if reversed_m>=cutoff:
                if self.departure_policy:
                    self.state='UNDOCK_STOP';self.stop_since=None
                    return Decision('UNDOCK_STOP',velocity=(0.,0.))
                self.order.pop(0);self.state='GO_TO_POST'
                return Decision('UNDOCK_COMPLETE',velocity=(0.,0.))
            return Decision('UNDOCK',velocity=(-.08,0.))
        if self.state in ('UNDOCK_STOP','DEPART_STOP','DEPART_CLEAR_STOP'):
            if abs(o.linear_speed_mps)>=.03 or abs(o.angular_speed_rps)>=.05:
                self.stop_since=None;return Decision(self.state,velocity=(0.,0.))
            if self.stop_since is None:self.stop_since=o.now
            if o.now-self.stop_since<self.departure_policy['stopped_hold_s']:return Decision(self.state,velocity=(0.,0.))
            if self.state=='DEPART_CLEAR_STOP':
                self.order.pop(0);self.state='GO_TO_POST'
                return Decision('DEPART_COMPLETE',velocity=(0.,0.))
            if self.state=='DEPART_STOP':
                self.departure_pull_start=o.pose;self.state='DEPART_PULL'
                return Decision('DEPART_PULL',velocity=(self.departure_policy['tangent_speed_mps'],0.))
            destination=self.posts[self.order[1]]['staging'] if len(self.order)>1 else nearest_exit(o.pose)
            self.departure_destination=destination
            error=wrap(math.atan2(destination[1]-o.pose[1],destination[0]-o.pose[0])-o.pose[2])
            self.departure_direction=1 if error>=0 else -1;self.departure_turn_start=o.pose[2];self.state='DEPART_TURN'
        if self.state=='DEPART_TURN':
            p=self.departure_policy
            rotation=self.departure_direction*wrap(o.pose[2]-self.departure_turn_start)
            if rotation>=p['turn_angle_rad']-p['turn_stop_lead_rad']:
                self.state='DEPART_STOP';self.stop_since=None
                return Decision('DEPART_STOP',velocity=(0.,0.))
            return Decision('DEPART_TURN',velocity=(p['turn_speed_mps'],self.departure_direction*p['turn_speed_mps']/p['turn_radius_m']))
        if self.state=='DEPART_PULL':
            x,y,yaw=self.departure_pull_start
            progress=(o.pose[0]-x)*math.cos(yaw)+(o.pose[1]-y)*math.sin(yaw)
            if progress<self.departure_policy['tangent_distance_m']:
                return Decision('DEPART_PULL',velocity=(self.departure_policy['tangent_speed_mps'],0.))
            self.state='DEPART_ALIGN'
        if self.state=='DEPART_ALIGN':
            p=self.departure_policy;target=self.departure_destination
            error=wrap(math.atan2(target[1]-o.pose[1],target[0]-o.pose[0])-o.pose[2])
            if abs(error)>math.pi/2:return Decision('DEPART_WAIT_ROUTE',velocity=(0.,0.),result='pullout destination is behind')
            if abs(error)<=p['handoff_heading_tolerance_rad']:
                if distance(o.pose,post['opening'])<p['handoff_clearance_m']:
                    return Decision('DEPART_WAIT_CLEARANCE',velocity=(0.,0.),result='post clearance not reached')
                self.state='DEPART_CLEAR_STOP';self.stop_since=None
                return Decision('DEPART_CLEAR_STOP',velocity=(0.,0.))
            return Decision('DEPART_ALIGN',velocity=(p['turn_speed_mps'],math.copysign(p['turn_speed_mps']/p['turn_radius_m'],error)))
