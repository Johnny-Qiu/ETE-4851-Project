"""Events 3/4 strategy cores. SI units, field map frame, explicit referee time.

Perception enters as observations; these classes never fabricate tracks/tags or
grant a valid hit/trade from a beep alone. See EVENTS.md for ROS integration.
"""
from dataclasses import dataclass, field
from itertools import permutations
import math

BOUND=15.24


def distance(a,b):return math.hypot(a[0]-b[0],a[1]-b[1])
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def zone(p):return (1 if p[0]>=0 else -1,1 if p[1]>=0 else -1)
def inside(p, margin=.5):return max(abs(p[0]),abs(p[1]))<=BOUND-margin


@dataclass
class Track:
    id: str
    x: float
    y: float
    vx: float=0.
    vy: float=0.
    seen: float=0.
    yaw: float=0.
    length: float=.4
    width: float=.25
    moving_for: float=0.
    known_post: bool=False
    grey_block: bool=False

    @property
    def xy(self):return self.x,self.y


@dataclass
class Observation:
    now: float
    pose: tuple
    tracks: list=field(default_factory=list)
    occupied_posts: set=field(default_factory=set)
    tags: dict=field(default_factory=dict)
    blocked_for: float=0.
    hit_confirmed: bool=False
    line_of_sight: object=lambda a,b:False
    linear_speed_mps: float=0.
    angular_speed_rps: float=0.


@dataclass
class Decision:
    state: str
    goal: tuple|None=None
    velocity: tuple|None=None
    beep_s: float=0.
    geofence: bool=True
    speed_limit: float|None=None
    result: str=''
    goal_checker: str='goal_checker'


def corners(pose,length,width):
    x,y,yaw=pose;c,s=math.cos(yaw),math.sin(yaw)
    return [(x+c*a-s*b,y+s*a+c*b) for a,b in
            ((length/2,width/2),(-length/2,width/2),(-length/2,-width/2),(length/2,-width/2))]


def exterior_gap(a,b):
    """Closest points of two oriented rectangular footprints (SAT + segments)."""
    separated=False
    for poly in (a,b):
        for p,q in zip(poly,poly[1:]+poly[:1]):
            axis=(p[1]-q[1],q[0]-p[0])
            pa=[x*axis[0]+y*axis[1] for x,y in a];pb=[x*axis[0]+y*axis[1] for x,y in b]
            if max(pa)<min(pb) or max(pb)<min(pa):separated=True
    if not separated:return 0.
    def point_segment(p,a,b):
        dx,dy=b[0]-a[0],b[1]-a[1]
        t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
        return distance(p,(a[0]+t*dx,a[1]+t*dy))
    return min(point_segment(p,u,v) for src,dst in ((a,b),(b,a))
               for p in src for u,v in zip(dst,dst[1:]+dst[:1]))


class Evader:
    def __init__(self, covers=(), speed=1.5, align_radius=None, straight_approach=False):
        candidates=[]
        for c in covers:
            norm=math.hypot(*c)
            if norm:candidates.append((c[0]+.65*c[0]/norm,c[1]+.65*c[1]/norm))
        candidates=[p for p in candidates if inside(p) and min(abs(p[0]),abs(p[1]))>=.5
                    and distance((0,0),p)/.6<55 and abs(p[0])+abs(p[1])+.6<=11]
        # No suitable cover is observable: explicit exposed fallback in the inner half.
        self.hide=min(candidates,key=lambda p:abs(p[0])+abs(p[1])) if candidates else (3.5,3.5)
        self.home=zone(self.hide);self.speed=speed;self.state='DEPLOY';self.arrive=None
        self.last_route=-math.inf;self.route=[];self.discovery_since=None
        self.align_radius=align_radius;self.align_goal=None;self.align_active=False;self.align_done=align_radius is None
        self.approach_done=align_radius is None or not straight_approach
        self.deploy_speed_limit=.4 if straight_approach else None

    def deployment_alignment(self,o):
        """Short forward arc goals warm-start a backwards-facing deployment.

        Nav2 plans/collision-checks every waypoint; no direct blind arc command.
        Complete each at measured rest before handing off the next goal.
        """
        if self.align_done:return None
        if self.align_goal is not None:
            if not (distance(o.pose,self.align_goal)<.15 and abs(wrap(o.pose[2]-self.align_goal[2]))<.15
                    and abs(o.linear_speed_mps)<.03 and abs(o.angular_speed_rps)<.05):return self.align_goal
            self.align_goal=None
        bearing=math.atan2(self.hide[1]-o.pose[1],self.hide[0]-o.pose[0]);error=wrap(bearing-o.pose[2])
        if abs(error)<=(math.pi/4 if self.align_active else math.pi/2):
            self.align_done=True;return None
        self.align_active=True;sign=1 if error>0 else -1
        sweep=sign*min(math.pi/2,abs(error)-math.pi/6);radius=1.5*self.align_radius
        yaw=wrap(o.pose[2]+sweep)
        self.align_goal=(o.pose[0]+sign*radius*(math.sin(yaw)-math.sin(o.pose[2])),
                         o.pose[1]-sign*radius*(math.cos(yaw)-math.cos(o.pose[2])),yaw)
        return self.align_goal

    def deployment_approach(self,o):
        if self.approach_done:return None
        yaw=math.atan2(-self.hide[1],-self.hide[0])
        # Approach the hide in its final forward direction. Intermediate heading
        # capture is broader; the original final hide tolerances stay unchanged.
        goal=(self.hide[0]-2*self.align_radius*math.cos(yaw),self.hide[1]-2*self.align_radius*math.sin(yaw),yaw)
        if distance(o.pose,goal)<.15 and abs(wrap(o.pose[2]-yaw))<math.pi/3 and abs(o.linear_speed_mps)<.03 and abs(o.angular_speed_rps)<.05:
            self.approach_done=True;return None
        return goal

    def tick(self,o):
        if o.hit_confirmed:return Decision('DONE',velocity=(0.,0.),result='hunter_hit')
        if o.now>=180:return Decision('DONE',velocity=(0.,0.),result='timeout_hunter_wins')
        if not inside(o.pose,0):return Decision('DONE',velocity=(0.,0.),result='out_of_bounds')
        hunters=[t for t in o.tracks if 0<=o.now-t.seen<.3 and not t.known_post and not t.grey_block]
        hunter=min(hunters,key=lambda t:distance(t.xy,o.pose)) if hunters else None
        if self.state=='DEPLOY':
            goal=(*self.hide,math.atan2(-self.hide[1],-self.hide[0]))
            if distance(o.pose,self.hide)<.15 and abs(wrap(o.pose[2]-goal[2]))<.15 and abs(o.linear_speed_mps)<.03 and abs(o.angular_speed_rps)<.05:
                self.arrive=o.now;self.state='HIDE'
            elif o.now>=55:
                return Decision('DONE',velocity=(0.,0.),result='deployment_deadline_missed')
            else:
                align=self.deployment_alignment(o)
                if align is not None:return Decision('DEPLOY_ALIGN',goal=align,speed_limit=.4)
                approach=self.deployment_approach(o)
                if approach is not None:return Decision('DEPLOY_APPROACH',goal=approach,speed_limit=.6)
                return Decision(self.state,goal=goal,speed_limit=self.deploy_speed_limit)
        if self.state=='HIDE':
            threat=False
            if hunter and o.now>=60:
                dx,dy=o.pose[0]-hunter.x,o.pose[1]-hunter.y
                toward=(hunter.vx*dx+hunter.vy*dy)>math.cos(math.pi/6)*math.hypot(hunter.vx,hunter.vy)*math.hypot(dx,dy) and math.hypot(hunter.vx,hunter.vy)>.05
                if toward:
                    if self.discovery_since is None:self.discovery_since=o.now
                else:self.discovery_since=None
                threat=distance(hunter.xy,o.pose)<4 or (self.discovery_since is not None and o.now-self.discovery_since>=1)
            elapsed=o.now-self.arrive
            away=hunter and distance(hunter.xy,o.pose)>6 and ((o.pose[0]-hunter.x)*hunter.vx+(o.pose[1]-hunter.y)*hunter.vy)<0
            escape_distance=abs(o.pose[0])+abs(o.pose[1])+.6
            deadline=min(self.arrive+100,180-escape_distance/self.speed-5)
            if threat or (elapsed>=60 and away) or o.now>=deadline:self.state='FLEE'
            else:return Decision('HIDE',velocity=(0.,0.))
        if self.state=='FLEE':
            sx,sy=self.home
            if o.pose[0]*sx<0 and o.pose[1]*sy<0:
                return Decision('DONE',velocity=(0.,0.),result='extracted')
            if not self.route or o.now-self.last_route>=1:
                # A hunter parked at the origin cannot defend the whole plane.
                # Candidate offsets are explicit strategy choices, not geometry.
                routes=[]
                for ex,ey in ((.3,.3),(1.5,.3),(.3,1.5),(1.5,1.5)):
                    end=(-sx*ex,-sy*ey)
                    routes.extend([[(end[0],o.pose[1]),end],[(o.pose[0],end[1]),end]])
                def clearance(route):
                    travel=sum(distance(a,b) for a,b in zip([o.pose]+route,route))
                    if not hunter:return (0.,-travel)
                    closest=math.inf;elapsed=0.;previous=o.pose
                    for target in route:
                        length=distance(previous,target);steps=max(1,int(length/.25))
                        for i in range(steps+1):
                            f=i/steps;t=elapsed+f*length/self.speed
                            q=(previous[0]+f*(target[0]-previous[0]),previous[1]+f*(target[1]-previous[1]))
                            closest=min(closest,distance(q,(hunter.x+hunter.vx*t,hunter.y+hunter.vy*t)))
                        elapsed+=length/self.speed;previous=target
                    return (closest,-travel)
                self.route=max(routes,key=clearance);self.last_route=o.now
            if len(self.route)>1 and distance(o.pose,self.route[0])<.2:self.route.pop(0)
            q=self.route[0]
            return Decision('FLEE',goal=(*q,math.atan2(q[1]-o.pose[1],q[0]-o.pose[0])),speed_limit=self.speed)


class Hunter:
    def __init__(self, search_points=(),speed=1.5,length=.4,width=.3,feedback_rate_hz=25):
        self.search_points=list(search_points);self.speed=speed;self.length=length;self.width=width
        self.shot_wait_s=.5+2/feedback_rate_hz  # full beep plus two feedback periods
        self.shots=[];self.previous={};self.hidden_zone={};self.search_index=0;self.state='START'

    def tick(self,o):
        if not inside(o.pose,0):return Decision('DONE',velocity=(0.,0.),result='out_of_bounds')
        if o.hit_confirmed:return Decision('DONE',velocity=(0.,0.),result='valid_hit')
        if o.now>=180:return Decision('DONE',velocity=(0.,0.),result='timeout_hunter_wins')
        if o.now<63:return Decision('START',velocity=(0.,0.))
        candidates=[t for t in o.tracks if 0<=o.now-t.seen<.3 and not t.known_post]
        holding=bool(self.shots and o.now-self.last_shot<self.shot_wait_s)
        if not candidates:
            if holding:return Decision('SHOT_WAIT',velocity=(0.,0.))
            self.state='SEARCH'
            if o.now<70:
                return Decision('SEARCH',goal=(.6,.6,math.pi/2),speed_limit=.3)
            if not self.search_points:
                # An Ackermann arc sweeps sensors; no in-place rotation/perimeter tour.
                return Decision('SEARCH',goal=(.6,.6,math.pi/2),speed_limit=.3)
            q=self.search_points[self.search_index%len(self.search_points)]
            if distance(o.pose,q)<.3:self.search_index+=1
            # Return through the centre between candidate/shadow viewpoints.
            return Decision('SEARCH',goal=(*q[:2],math.atan2(-q[1],-q[0])))
        def rank(t):
            moving=math.hypot(t.vx,t.vy)>.05 and t.moving_for>=1
            return (10 if moving else 1 if t.grey_block else 4)/max(.5,distance(t.xy,o.pose)/self.speed)
        target=max(candidates,key=rank)
        self.hidden_zone.setdefault(target.id,zone(target.xy))
        own=corners(o.pose,self.length,self.width)
        gap=exterior_gap(own,corners((*target.xy,target.yaw),target.length,target.width))
        previous=self.previous.get(target.id);self.previous[target.id]=(o.now,gap)
        if holding:return Decision('SHOT_WAIT',velocity=(0.,0.))
        closing=previous is not None and o.now>previous[0] and gap<previous[1]-.001
        sx,sy=self.hidden_zone[target.id]
        safe_distance=math.hypot(max(0,target.x*sx),max(0,target.y*sy))
        if target.x*sx<0 and target.y*sy<0:return Decision('DONE',velocity=(0.,0.),result='evader_extracted')
        n=len(self.shots)
        if n==3 and o.now-self.last_shot>=.5:
            return Decision('DONE',velocity=(0.,0.),result='three_shots_await_referee')
        thresholds=(.4,.3,.2)
        closer=n==0 or gap<self.shots[-1]-(.08 if n==1 else .001)
        ready=n<3 and (n==0 or o.now-self.last_shot>=.5)
        ladder=ready and gap<thresholds[n] and closer
        last_chance=ready and safe_distance<.5 and gap<.457
        if closing and (ladder or last_chance) and o.line_of_sight(o.pose,target.xy):
            self.shots.append(gap);self.last_shot=o.now
            return Decision('SHOOT',velocity=(0.,0.),beep_s=.5,result='shot_attempt')
        # Intercept a predicted position we can reach first, preferring the
        # diagonal escape crossing over a trailing straight chase.
        intercept=None
        for i in range(1,81):
            t=i*.1;q=(target.x+target.vx*t,target.y+target.vy*t)
            if inside(q) and distance(o.pose,q)/self.speed<=t:
                intercept=q;break
        if intercept is None:
            intercept=target.xy
        heading=math.atan2(intercept[1]-o.pose[1],intercept[0]-o.pose[0])
        # A goal at the detected centre is occupied and may never produce a path.
        # Support along the approach axis plus a 0.25 m strategy gap leaves a
        # feasible goal inside shot range. Runtime own dimensions come from CAD.
        relative=heading-target.yaw
        support=(abs(math.cos(relative))*target.length+abs(math.sin(relative))*target.width)/2
        stand_off=self.length/2+support+.25
        goal=(intercept[0]-stand_off*math.cos(heading),intercept[1]-stand_off*math.sin(heading),heading)
        return Decision('INTERCEPT',goal=goal,speed_limit=self.speed)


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
        if self.state in ('GO_TO_POST','STAGE_STOP'):
            stopped=abs(o.linear_speed_mps)<.03 and abs(o.angular_speed_rps)<.05
            stage=post['staging']
            # Give the forward servo another 0.25 m of runway. The reference
            # staging pose remains the route-budget and post-order reference.
            goal=(stage[0]+.25*nx,stage[1]+.25*ny,stage[2])
            at_goal=distance(o.pose,goal)
            at_stage=distance(o.pose,stage)
            # Leave enough forward travel to remove the measured offset
            # before the original, tighter pocket-entry gate.
            capture=(tag_ready and min(at_goal,at_stage)<.4 and .74<=tag['back_wall_distance_m']<=1.25
                     and abs(tag['lateral_m'])<=min(.16,.32*(tag['back_wall_distance_m']-.35))
                     and abs(tag['yaw_error_rad'])<=.18)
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
            elif not occupied and min(at_stage,at_goal)<.12 and abs(wrap(o.pose[2]-post['yaw']))<.06 and stopped:
                self.state='DOCK'
            else:
                self.state='GO_TO_POST'
                return Decision(self.state,goal=goal,speed_limit=.2 if occupied or at_goal<.5 else self.speed,goal_checker='staging_goal_checker')
        if self.state=='DOCK':
            if not tag_ready:
                return Decision('DOCK_WAIT_PERCEPTION',velocity=(0.,0.))
            if self.wheels_inside(o.pose,post) and .03<=tag['back_wall_distance_m']<=.07:
                self.trade_until=o.now+.5;self.state='BEEP'
                return Decision('BEEP',velocity=(0.,0.),beep_s=.5)
            outer=tag['back_wall_distance_m']>.35
            if abs(tag['lateral_m'])>(.17 if outer else .04) or abs(tag['yaw_error_rad'])>(.60 if outer else .12):
                # Re-stage via Nav2 instead of trying an impossible stationary turn.
                self.state='GO_TO_POST';return Decision('REALIGN',velocity=(0.,0.))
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
