"""Event 3 Hunter strategy core. See event_common.py for shared types and geometry."""
import math

from .event_common import BOUND, Decision, corners, distance, exterior_gap, inside, wrap, zone


# Search viewpoints visited around the field (adjacent zones in turn), never
# back through the centre: the Hunter heads for the centre only once a found
# Evader moves (cut_off). Strategy positions, not measurements.
SEARCH_RING=((-5.,5.),(5.,5.),(5.,-5.),(-5.,-5.))


class Hunter:
    def __init__(self, search_points=SEARCH_RING,speed=1.5,length=.4,width=.3,feedback_rate_hz=25):
        self.search_points=list(search_points);self.search_index=None;self.speed=speed;self.length=length;self.width=width
        self.shot_wait_s=.5+2/feedback_rate_hz  # full beep plus two feedback periods
        self.shots=[];self.previous={};self.hidden_zone={};self.state='START'
        # Strategy tunables, not measurements: effective chase speed including
        # Nav2 replanning (fleeing-opponent sim runs averaged well under 1 m/s),
        # time to start a new goal, and goal-change hysteresis.
        self.intercept_speed=.6;self.replan_s=1.;self.goal_hysteresis_m=.4;self.goal=None
        self.goal_hold_s=2.;self.goal_jump_m=1.5;self.goal_time=-math.inf

    def tick(self,o):
        if not inside(o.pose,0):return Decision('DONE',velocity=(0.,0.),result='out_of_bounds')
        if o.hit_confirmed:return Decision('DONE',velocity=(0.,0.),result='valid_hit')
        if o.now>=180:return Decision('DONE',velocity=(0.,0.),result='timeout_hunter_wins')
        if o.now<63:return Decision('START',velocity=(0.,0.))
        # Cinder blocks are cover to look behind, never a target to approach or
        # shoot (a parked-target first shot would otherwise waste a shot on one).
        candidates=[t for t in o.tracks if 0<=o.now-t.seen<.3 and not t.known_post and not t.grey_block]
        holding=bool(self.shots and o.now-self.last_shot<self.shot_wait_s)
        if not candidates:
            if holding:return Decision('SHOT_WAIT',velocity=(0.,0.))
            self.state='SEARCH'
            if o.now<70:
                return Decision('SEARCH',goal=(.6,.6,math.pi/2),speed_limit=.3)
            if not self.search_points:
                # An Ackermann arc sweeps sensors; no in-place rotation/perimeter tour.
                return Decision('SEARCH',goal=(.6,.6,math.pi/2),speed_limit=.3)
            ring=self.search_points
            if self.search_index is None:
                self.search_index=min(range(len(ring)),key=lambda i:distance(o.pose,ring[i]))
            q=ring[self.search_index%len(ring)]
            if distance(o.pose,q)<.5:
                self.search_index+=1;q=ring[self.search_index%len(ring)]
            # Arrive heading on toward the next viewpoint, so the Ackermann car
            # keeps rolling around the ring instead of turning back.
            after=ring[(self.search_index+1)%len(ring)]
            return Decision('SEARCH',goal=(*q[:2],math.atan2(after[1]-q[1],after[0]-q[0])))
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
        cut=self.cut_off(o.pose,target,(sx,sy))
        if cut is not None:return Decision('INTERCEPT',goal=self.steady(cut,o.now,heading=False),speed_limit=self.speed)
        if math.hypot(target.vx,target.vy)<=.05:
            return Decision('INTERCEPT',goal=self.steady(self.centreline_side(o.pose,target),o.now),speed_limit=self.speed)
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
        return Decision('INTERCEPT',goal=self.steady(goal,o.now),speed_limit=self.speed)

    def centreline_side(self,pose,target):
        """Shot-range goal on the parked Evader's side facing the nearer centreline.

        Its escape must cross x=0 or y=0; the nearer line is its shortest way
        out, so park between it and that line, facing it. If it bolts we are
        already across its route instead of behind it (hunter_flee_side_fast
        lost ~10 s turning round after a head-on approach). Near-equal lines:
        take the side we reach first.
        """
        sides=[]
        for axis in (0,1):
            sign=1 if target.xy[axis]>=0 else -1
            heading=(sign*math.pi/2 if axis else (0. if sign>0 else math.pi))
            relative=heading-target.yaw
            support=(abs(math.cos(relative))*target.length+abs(math.sin(relative))*target.width)/2
            stand_off=self.length/2+support+.25
            goal=(target.x-stand_off*math.cos(heading),target.y-stand_off*math.sin(heading),heading)
            sides.append((abs(target.xy[axis]),distance(pose,goal),goal))
        near,far=sorted(sides,key=lambda s:s[0])
        if far[0]-near[0]<.5:near=min(sides,key=lambda s:s[1])
        return near[2]

    def cut_off(self,pose,target,home):
        """Block a fleeing Evader on its way into the diagonally opposite zone.

        Entering that zone means crossing x=0 and/or y=0, so its entry point is
        known from where it is now. Stand on the straight path to that entry
        at the first point we reach before it does; otherwise guard the entry.
        Returns None (lead the target instead) if it moves clearly away.
        """
        sx,sy=home
        speed=math.hypot(target.vx,target.vy)
        entry=(target.x if target.x*sx<0 else 0.,target.y if target.y*sy<0 else 0.)
        to_entry=distance(target.xy,entry)
        if speed<=.05 or to_entry<.3:return None
        # Sideways motion (e.g. along y=4 through a side zone) still ends at
        # an axis crossing: only a target clearly moving away is led instead.
        along=(target.vx*(entry[0]-target.x)+target.vy*(entry[1]-target.y))/(speed*to_entry)
        if along<-.05:return None
        if along<.5:
            # Mostly sideways: its crossing slides with it, and each goal change
            # costs ~1 s stopped (hunter_flee_mirror_fast: 7 changes in 12 s).
            # Aim at the crossing from where it will be when we get there.
            tau=min(4.,distance(pose,entry)/self.intercept_speed);lim=BOUND-.5
            ahead=(max(-lim,min(lim,target.x+target.vx*tau)),max(-lim,min(lim,target.y+target.vy*tau)))
            entry=(ahead[0] if ahead[0]*sx<0 else 0.,ahead[1] if ahead[1]*sy<0 else 0.)
            to_entry=distance(target.xy,entry)
            if to_entry<.3:return None
        point=entry
        for i in range(1,int(to_entry/.1)+1):
            s=i*.1;f=s/to_entry
            q=(target.x+f*(entry[0]-target.x),target.y+f*(entry[1]-target.y))
            if distance(pose,q)/self.intercept_speed+self.replan_s<=s/speed:
                point=q;break
        # Arrive along our own direction of travel: an Ackermann car told to
        # turn and face the oncoming Evader shuffled ~1 m in 12 s
        # (hunter_flee_mirror_fast). Already there: face the Evader.
        if distance(pose,point)<.3:return (*point,math.atan2(target.y-point[1],target.x-point[0]))
        return (*point,math.atan2(point[1]-pose[1],point[0]-pose[0]))

    def steady(self,goal,now,heading=True):
        """Keep the active Nav2 goal unless the new one moved meaningfully.

        event_node cancels, stops and replans on every changed goal, so a goal
        that follows a moving target every tick stalls the car (fleeing-opponent
        runs averaged ~0.3 m/s). Travel-direction headings change as we drive,
        so cut-off goals compare position only. A goal is also held for
        goal_hold_s unless the new one is a jump (target turned).
        """
        last=self.goal
        if last is not None:
            moved=distance(goal,last)
            if moved<self.goal_hysteresis_m and (not heading or abs(wrap(goal[2]-last[2]))<.5):return last
            if moved<self.goal_jump_m and now-self.goal_time<self.goal_hold_s:return last
        self.goal=goal;self.goal_time=now;return goal
