"""Event 4 Trading Post strategy core. See event_common.py for shared types and geometry."""
from itertools import permutations
import math
import os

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


# Pre-staging waypoint (roadmap S1, candidate A). The S1 post_4 failure was MPPI shunting near staging after
# arriving at full speed with the heading ~2.6 rad from the staging yaw. A waypoint further out on the staging
# axis, facing the post, makes the last stretch into staging straight and aligned. Every number is a named,
# retunable strategy value, not a measurement.
PRESTAGE_DISTANCE_M=2.0      # roadmap range 1.5-2.5 m; 5x the 0.3965 m equivalent minimum radius of straight run-in
PRESTAGE_CAPTURE_M=.6        # switch to staging inside this radius: looser than the 0.10 m staging checker, so the
                             # car need not settle exactly, and still leaves >=1.4 m of straight run-in
PRESTAGE_HEADING_RAD=.35     # ...and only with the heading within 20 deg of the staging yaw
PRESTAGE_TIMEOUT_S=30.       # S1 route-to-capture took 22.6 s (pass) / 57.2 s (fail): after 30 s fall back to the
                             # direct staging goal (the previous behaviour), so the waypoint can never strand the car
PRESTAGE_SKIP_M=1.           # already within 1 m of staging (REALIGN, a start at staging): go straight to staging
FINAL_APPROACH_SPEED_MPS=.5  # run-in speed cap after the waypoint; S1 seed 1 reached staging at 0.99 m/s and shunted


# Known cinder blocks (Event 4 obstacles; docs/RULES_CHANGES.md proposal, config/event4_blocks.json). Nav2 drives
# around them on routed legs; these values guard the Trader's OWN decisions: where it parks Nav2 (prestage) and its
# open-loop departure, which no costmap checks. With no obstacles given, nothing below changes behaviour.
# Retunable strategy values, not measurements; sized in simulation/trader2d (README there).
BLOCK_CLEARANCE_M=.15        # gap between the car's footprint disk and a block along the departure turn and pull
PRESTAGE_CLEARANCE_M=.30     # gap at the prestage waypoint and along its straight run-in to staging (Nav2 needs room
                             # to park there and drive straight in; ~ the costmap inflation)
PRESTAGE_MIN_M=PRESTAGE_SKIP_M  # shortest prestage worth sending; with no clear one, drive straight to staging
PRESTAGE_STEP_M=.25          # prestage search step, from PRESTAGE_DISTANCE_M down
DEPART_EXTRA_PULL_M=1.       # departure turned away from a block: pull straight at most this much further to clear
                             # the post before handing the route to Nav2
BODY_RADIUS_M=.221           # footprint disk if no departure policy (policy footprint_radius_m, nav2 footprint)


def box_gap(p,box):
    """Distance from point p to an oriented box (cx, cy, yaw, length, width); 0 inside."""
    cx,cy,yaw,length,width=box[:5];dx,dy=p[0]-cx,p[1]-cy;c,s=math.cos(yaw),math.sin(yaw)
    return math.hypot(max(abs(dx*c+dy*s)-length/2,0.),max(abs(-dx*s+dy*c)-width/2,0.))


def arc_poses(pose,direction,radius,angle,step=.05):
    """Poses along a forward arc (direction +1 left, -1 right) of the given radius and turn angle."""
    x,y,yaw=pose;n=max(1,int(math.ceil(radius*abs(angle)/step)));k=direction/radius;out=[]
    for i in range(1,n+1):
        new=yaw+direction*abs(angle)*i/n
        out.append((x+(math.sin(new)-math.sin(yaw))/k,y-(math.cos(new)-math.cos(yaw))/k,new))
    return out


def straight_poses(pose,length,step=.05):
    x,y,yaw=pose;n=max(1,int(math.ceil(abs(length)/step)))
    return [(x+length*i/n*math.cos(yaw),y+length*i/n*math.sin(yaw),yaw) for i in range(1,n+1)]


def prestage_setting():
    """TRADER_PRESTAGE=off selects the previous direct-to-staging behaviour (kept until Johnny accepts the change);
    a number overrides the waypoint distance in metres."""
    value=os.environ.get('TRADER_PRESTAGE','').strip().lower()
    if value in ('off','0','none','false'):return None
    return float(value) if value else PRESTAGE_DISTANCE_M


class TradingPost:
    def __init__(self,base,posts,wheelbase=.225,track=.195,speed=1.,time_limit=None,missed_penalty=None,departure_policy=None,
                 prestage_distance_m='default',obstacles=()):
        self.posts={p['id']:p for p in posts};self.estimate,self.order=plan_posts(base,posts,speed)
        self.wheelbase=wheelbase;self.track=track;self.speed=speed
        self.state='GO_TO_POST';self.visited=set();self.attempted=set();self.undock_start=None
        self.time_limit=time_limit;self.missed_penalty=missed_penalty;self.trade_until=None
        self.skipped=set()
        self.departure_policy=departure_policy;self.stop_since=None;self.departure_turn_start=None;self.departure_direction=1
        self.departure_destination=None;self.departure_pull_start=None
        self.prestage_distance_m=prestage_setting() if prestage_distance_m=='default' else prestage_distance_m
        if self.prestage_distance_m is not None and not (math.isfinite(self.prestage_distance_m) and self.prestage_distance_m>0):
            raise ValueError('prestage distance must be positive, or None for direct staging')
        self.prestage_post=None;self.prestage_since=None;self.prestage_cleared=None
        # Known blocks (cx, cy, yaw, length, width); the footprint is checked as a disk (conservative at any heading).
        self.obstacles=[tuple(float(v) for v in b[:5]) for b in obstacles]
        self.body_radius=departure_policy['footprint_radius_m'] if departure_policy else BODY_RADIUS_M
        self.prestage_distances={};self.departure_flipped=False
        # Organizer values stay unset by default; never invent a missed-post penalty.
        while time_limit is not None and missed_penalty is not None and self.estimate>time_limit and len(self.order)>1:
            alternatives=[]
            for pid in self.order:
                cost,order=plan_posts(base,[self.posts[p] for p in self.order if p!=pid],speed)
                alternatives.append((cost,pid,order))
            cost,pid,order=min(alternatives)
            if self.estimate-cost<=missed_penalty:break
            self.skipped.add(pid);self.order=order;self.estimate=cost

    def clearance(self,poses):
        """Smallest gap between the footprint disk at any of the poses and a known block (inf with none)."""
        if not self.obstacles:return math.inf
        return min(box_gap(p,b) for p in poses for b in self.obstacles)-self.body_radius

    def prestage_distance(self,post):
        """prestage_distance_m, shortened in PRESTAGE_STEP_M steps until the waypoint and the straight run-in to
        staging keep PRESTAGE_CLEARANCE_M from every known block; None = no clear waypoint, go direct to staging."""
        if self.prestage_distance_m is None or not self.obstacles:return self.prestage_distance_m
        if post['id'] not in self.prestage_distances:
            nx,ny=post['outward'];x,y,yaw=post['staging'];outward=(x,y,math.atan2(ny,nx));found=None;d=self.prestage_distance_m
            while d>=PRESTAGE_MIN_M-1e-9:
                end=(x+nx*d,y+ny*d)
                if inside(end,1.) and self.clearance(straight_poses(outward,d,.1))>=PRESTAGE_CLEARANCE_M:found=d;break
                d-=PRESTAGE_STEP_M
            self.prestage_distances[post['id']]=found
        return self.prestage_distances[post['id']]

    def prestage_pose(self,post):
        """On the staging axis, prestage_distance_m further out (shortened near known blocks), facing the post like
        the staging pose; None when no waypoint is clear of the blocks."""
        d=self.prestage_distance(post)
        if d is None:return None
        nx,ny=post['outward'];x,y,yaw=post['staging']
        return (x+nx*d,y+ny*d,yaw)

    def exit_goal(self,p):
        """nearest_exit, or with known blocks the nearest boundary whose straight run keeps BLOCK_CLEARANCE_M."""
        if not self.obstacles:return nearest_exit(p)
        candidates=sorted([(BOUND+.3,p[1],0.),(-BOUND-.3,p[1],math.pi),(p[0],BOUND+.3,math.pi/2),(p[0],-BOUND-.3,-math.pi/2)],
                          key=lambda q:distance(p,q))
        for q in candidates:
            if self.clearance(straight_poses((p[0],p[1],q[2]),distance(p,q),.1))>=BLOCK_CLEARANCE_M:return q
        return candidates[0]

    def departure_clearance(self,pose,direction,destination,flipped):
        """Block clearance of the open-loop departure from the stopped undock pose: the quarter turn, the pull and
        (unflipped) the align arc toward the destination; a flipped departure pulls up to DEPART_EXTRA_PULL_M more."""
        p=self.departure_policy;poses=arc_poses(pose,direction,p['turn_radius_m'],p['turn_angle_rad'])
        poses+=straight_poses(poses[-1],p['tangent_distance_m']+(DEPART_EXTRA_PULL_M if flipped else 0.))
        if not flipped:
            end=poses[-1];error=wrap(math.atan2(destination[1]-end[1],destination[0]-end[0])-end[2])
            if abs(error)<=math.pi/2:poses+=arc_poses(end,1 if error>=0 else -1,p['turn_radius_m'],abs(error))
        return self.clearance(poses)

    def approach(self,o,pid,post,at_stage,occupied):
        """Nav2 goal for GO_TO_POST: the pre-staging waypoint first, then staging."""
        staging=tuple(post['staging'])
        if self.prestage_distance_m is None or occupied:
            return Decision('GO_TO_POST',goal=staging,speed_limit=.2 if occupied or at_stage<.5 else self.speed,goal_checker='staging_goal_checker')
        if self.prestage_post!=pid:
            self.prestage_post,self.prestage_since=pid,o.now
            if at_stage<=PRESTAGE_SKIP_M or self.prestage_pose(post) is None:self.prestage_cleared=pid
        if self.prestage_cleared!=pid:
            waypoint=self.prestage_pose(post)
            reached=distance(o.pose,waypoint)<=PRESTAGE_CAPTURE_M and abs(wrap(o.pose[2]-post['yaw']))<=PRESTAGE_HEADING_RAD
            if reached or o.now-self.prestage_since>PRESTAGE_TIMEOUT_S:
                self.prestage_cleared=pid
            else:
                # Same state name, so audits and replays that key on GO_TO_POST are unchanged.
                return Decision('GO_TO_POST',goal=waypoint,speed_limit=self.speed,goal_checker='staging_goal_checker',result='prestage')
        return Decision('GO_TO_POST',goal=staging,speed_limit=.2 if at_stage<.5 else min(self.speed,FINAL_APPROACH_SPEED_MPS),
                        goal_checker='staging_goal_checker')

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
            return Decision('EXIT',goal=self.exit_goal(o.pose),geofence=False,speed_limit=self.speed)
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
                return self.approach(o,pid,post,at_stage,occupied)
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
            destination=self.posts[self.order[1]]['staging'] if len(self.order)>1 else self.exit_goal(o.pose)
            self.departure_destination=destination
            error=wrap(math.atan2(destination[1]-o.pose[1],destination[0]-o.pose[0])-o.pose[2])
            self.departure_direction=1 if error>=0 else -1;self.departure_flipped=False
            if self.obstacles:
                # Turn toward the destination unless that sweep comes within BLOCK_CLEARANCE_M of a known block and
                # the other way is clearer; a flipped departure hands off to Nav2 without the align arc.
                toward=self.departure_clearance(o.pose,self.departure_direction,destination,False)
                if toward<BLOCK_CLEARANCE_M and self.departure_clearance(o.pose,-self.departure_direction,destination,True)>toward:
                    self.departure_direction=-self.departure_direction;self.departure_flipped=True
            self.departure_turn_start=o.pose[2];self.state='DEPART_TURN'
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
        if self.state=='DEPART_ALIGN' and self.departure_flipped:
            # Turned away from a block: keep pulling straight until clear of the post, then Nav2 routes from here.
            p=self.departure_policy;x,y,yaw=self.departure_pull_start
            progress=(o.pose[0]-x)*math.cos(yaw)+(o.pose[1]-y)*math.sin(yaw)
            if distance(o.pose,post['opening'])>=p['handoff_clearance_m'] or progress>=p['tangent_distance_m']+DEPART_EXTRA_PULL_M:
                self.state='DEPART_CLEAR_STOP';self.stop_since=None
                return Decision('DEPART_CLEAR_STOP',velocity=(0.,0.),result='departure turned away from a block')
            return Decision('DEPART_ALIGN',velocity=(p['tangent_speed_mps'],0.),result='departure turned away from a block')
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
