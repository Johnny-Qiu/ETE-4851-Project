"""Event 3 Hunter strategy core. See event_common.py for shared types and geometry."""
import math

from .event_common import Decision, corners, distance, exterior_gap, inside, zone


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
        # A parked Evader never closes the gap: for the first shot a steady
        # gap on a stationary target is as good as a closing one (hunter
        # seeds 20261201 idled ~5 s in range until the Evader moved). Later
        # ladder shots still require closing.
        stationary=math.hypot(target.vx,target.vy)<=.05
        closing=closing or (not self.shots and stationary and previous is not None
                            and o.now>previous[0] and gap<=previous[1]+.001)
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
