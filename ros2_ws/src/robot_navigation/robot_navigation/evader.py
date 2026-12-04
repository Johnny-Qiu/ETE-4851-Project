"""Event 3 Evader strategy core. See event_common.py for shared types and geometry."""
import math

from .event_common import Decision, distance, inside, wrap, zone


class Evader:
    def __init__(self, covers=(), speed=1.5, align_radius=None, straight_approach=False,
                 hide_offset=1.0, hide_pick='farthest', threat_radius=4., route_score='clearance',
                 escape_offsets=((.3,.3),(1.5,.3),(.3,1.5),(1.5,1.5)), hunter_speed=None):
        # Tunables. hide_offset 1.0 (was 0.65: nose 0.25 m from the cover, forward exit hit it in 89/100 sim
        # matches) and hide_pick farthest (was nearest) chosen in simulation/match2d, seeds 100-199: Evader
        # wins 8 % -> 16 %, contact matches 89 -> 6. Other defaults are the original behaviour.
        #   hide_offset    m beyond the cover's centre, away from the origin
        #   hide_pick      'nearest' (smallest escape) or 'farthest' (largest escape still <= 11 m)
        #   threat_radius  visible Hunter closer than this -> FLEE
        #   route_score    'clearance' (closest approach to the Hunter's straight-line prediction) or
        #                  'advantage' (min over the route of Hunter time-to-point minus our time-to-point)
        #   escape_offsets crossing points (ex, ey) inside the safe zone that the routes aim for
        self.hide_offset=hide_offset;self.threat_radius=threat_radius;self.route_score=route_score
        self.escape_offsets=tuple(escape_offsets);self.hunter_speed=hunter_speed or speed
        candidates=[]
        for c in covers:
            norm=math.hypot(c[0],c[1])
            if norm:candidates.append((c[0]+hide_offset*c[0]/norm,c[1]+hide_offset*c[1]/norm))
        candidates=[p for p in candidates if inside(p) and min(abs(p[0]),abs(p[1]))>=.5
                    and distance((0,0),p)/.6<55 and abs(p[0])+abs(p[1])+.6<=11]
        # No suitable cover is observable: explicit exposed fallback in the inner half.
        l1=lambda p:abs(p[0])+abs(p[1])
        pick=max if hide_pick=='farthest' else min
        self.hide=pick(candidates,key=l1) if candidates else (3.5,3.5)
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
                threat=distance(hunter.xy,o.pose)<self.threat_radius or (self.discovery_since is not None and o.now-self.discovery_since>=1)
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
                for ex,ey in self.escape_offsets:
                    end=(-sx*ex,-sy*ey)
                    routes.extend([[(end[0],o.pose[1]),end],[(o.pose[0],end[1]),end]])
                def clearance(route):
                    travel=sum(distance(a,b) for a,b in zip([o.pose]+route,route))
                    if not hunter:return (0.,-travel)
                    if self.route_score=='advantage':
                        # Equal-speed pursuit: we are safe where we arrive first. Score the worst point.
                        worst=math.inf;elapsed=0.;previous=o.pose
                        for target in route:
                            length=distance(previous,target);steps=max(1,int(length/.25))
                            for i in range(steps+1):
                                f=i/steps;q=(previous[0]+f*(target[0]-previous[0]),previous[1]+f*(target[1]-previous[1]))
                                worst=min(worst,distance(q,hunter.xy)/self.hunter_speed-(elapsed+f*length/self.speed))
                            elapsed+=length/self.speed;previous=target
                        return (worst,-travel)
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
