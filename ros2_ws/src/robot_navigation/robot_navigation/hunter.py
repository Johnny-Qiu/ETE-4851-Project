"""Event 3 Hunter strategy core. See event_common.py for shared types and geometry."""
import math
from dataclasses import replace

from .event_common import BLOCK_STILL_MARGIN_M, BOUND, Decision, corners, distance, exterior_gap, inside, on_block_track, wrap, zone
from .search_map import SearchMap, as_box


# Search viewpoints visited around the field (adjacent zones in turn), never
# back through the centre: the Hunter heads for the centre only once a found
# Evader moves (cut_off). Strategy positions, not measurements.
SEARCH_RING=((-5.,5.),(5.,5.),(5.,-5.),(-5.,-5.))


def spiral_points(r0=1.5,dr=3.,per_turn=4,r_max=11.,start=0.,turn=1,back_in=True):
    """Search viewpoints on an outward Archimedean spiral from near the origin.

    Starts r0 from the centre at angle `start` (the heading we already face, so
    the Ackermann car rolls straight into it) and grows dr per revolution with
    per_turn points a turn, to r_max. Near cover is checked first, while the
    Evader must stay parked; back_in then spirals in again toward the centre,
    where every late escape converges. Strategy shape, not measurements.
    """
    step=2*math.pi/per_turn;pts=[];i=0
    while True:
        r=r0+dr*i/per_turn
        if r>r_max:break
        a=start+turn*i*step;pts.append((r*math.cos(a),r*math.sin(a)));i+=1
    if back_in and len(pts)>1:
        # Same pitch on the way in, continuing round the same way (no reversal).
        a0=start+turn*(i-1)*step;r_last=r0+dr*(i-1)/per_turn
        for j in range(1,i):
            pts.append(((r_last-dr*j/per_turn)*math.cos(a0+turn*j*step),(r_last-dr*j/per_turn)*math.sin(a0+turn*j*step)))
    return pts


class Hunter:
    def __init__(self, search_points=None,speed=1.5,length=.4,width=.3,feedback_rate_hz=25,spiral=None,covers=(),search='spiral',blocks=()):
        # search_points=None: outward spiral (spiral_points, kwargs in `spiral`)
        # rotated at the first SEARCH tick to start ahead of our heading.
        self.spiral=dict(spiral or {}) if search_points is None else None
        self.search_points=[] if search_points is None else list(search_points)
        self.search_index=None;self.speed=speed;self.length=length;self.width=width
        self.shot_wait_s=.5+2/feedback_rate_hz  # full beep plus two feedback periods
        self.shots=[];self.previous={};self.hidden_zone={};self.state='START'
        # Strategy tunables, not measurements: effective chase speed including
        # Nav2 replanning (fleeing-opponent sim runs averaged well under 1 m/s),
        # time to start a new goal, and goal-change hysteresis.
        self.intercept_speed=1.2;self.replan_s=1.;self.goal_hysteresis_m=.4;self.goal=None
        self.goal_hold_s=2.;self.goal_jump_m=1.5;self.goal_time=-math.inf
        # Horizon of the straight-line prediction; reach: we only need to get
        # within shot range of the point, not onto it.
        self.horizon_s=12.;self.reach_m=.5
        # event_node replaces our Nav2 goal in place instead of cancel+stop.
        self.preempt_goals=True
        # Target memory: after losing sight (occluded by cover while it flees)
        # keep chasing its dead-reckoned position this long instead of resuming
        # the search tour. Never shoots without a fresh track. Strategy tunable.
        self.memory_s=4.;self.lost=None;self.rejoin_m=3.
        # Chase tunables (match2d hunter_bench). guard_away (off: no gain on held-out seeds): an Evader moving
        # away from its entry (reversing out of a hide) will turn back toward
        # it, so guard its shortest escape line, assuming it runs at
        # evader_speed, instead of leading the reverse. close_m: inside this
        # gap a moving target is chased directly, close_lead_s ahead (<0: the
        # earliest point on its line we can reach, cap 2 s), with no
        # goal hold (a 2 s hold at ~1 m/s let it slip past at 0.5 m).
        self.guard_away=False;self.evader_speed=1.2;self.close_m=3.;self.close_lead_s=-1.
        # Shot gap from a LiDAR track: the track centre is the centroid of the faces we see (nearer than the body
        # centre) and its PCA yaw is off for a corner view, so the gap reads 0.09-0.14 m short head-on (laptop T2,
        # SHARED_NOTES 2026-12-08). shot_back_m pushes the box back along the line of sight (0.07 = 0 misses vs the
        # Friday twin, league 82.5 -> 84.7 %; Friday default, planner 2026-12-08 21:20). shot_yaw_vel (yaw from velocity) is worse: keep 0.
        self.shot_back_m=.07;self.shot_yaw_vel=0.
        # Close-range goals are replaced at most this often (Nav2 replans each one).
        self.close_replan_s=.2
        # Close pursuit only for a target at least this fast: a noisy track of a
        # parked Evader shows ~0.3 m/s at 0.1 m position noise (match2d).
        self.close_min_speed=.05
        # Close pursuit goal at least this far from us (0: off), see pursue.
        # match2d 12 m pinwheel league, fresh seeds 7000: 82.0 -> 85.3 % (juker
        # 90 -> 100, edge 83 -> 93), no opponent worse; 2 m 85.7 %. Untargeted
        # (every moving target): 1 m 77 %, 1.5 m 55 %.
        self.close_goal_min_m=1.5
        # ... only in a tail chase: target at least this fast, moving away
        # from us (cosine between its velocity and our bearing to it).
        self.tail_min_speed=.5;self.tail_cos=.7
        # Hold still after placement (1:00) until this referee time, for the
        # tracker to settle. Strategy tunable.
        self.start_s=63.
        # search 'shadow' (search_map.py): go only where our LiDAR has not
        # looked yet, behind the known covers (posts file + cinder block
        # tracks). 'spiral' / search_points: the older blind tours.
        self.search=search;self.covers=[as_box(c) for c in covers];self.map=None
        # Known cinder blocks (x, y, yaw, length, width) from the match layout. The
        # car's LiDAR tracker never sets grey_block (that needs the camera), so a
        # still block face looks like a parked Evader: CoppeliaSim C2 2026-12-08,
        # 11/12 Hunter losses = all three shots at a block ~0.4 m away. A track
        # inside a block footprint grown by block_margin_m is never a target.
        self.blocks=[tuple(b) for b in blocks];self.block_margin_m=.1
        # Still tracks: block_still_margin_m (event_common.on_block_track, grass 12-11: the Hunter shot a block 0.3-0.6 m off its map spot).
        self.block_still_margin_m=BLOCK_STILL_MARGIN_M
        # Our LiDAR as the map assumes it (event_node / match2d set these):
        # range, field of view (front half on our car), mount ahead of centre.
        # A cell counts as seen only inside range minus search_margin_m.
        self.sensor_range=10.;self.sensor_fov=math.pi;self.sensor_offset=.14;self.search_margin_m=1.
        self.view=None;self.view_time=-math.inf;self.view_timeout_s=10.;self.map_time=-math.inf
        self.view_check=-math.inf;self.chased=False
        # Viewpoints within this distance of the centre (None: anywhere), and
        # shadow search only until this referee time, then the spiral (an
        # Evader may leave its hide from ~1:08; the centre is on every escape).
        self.search_max_radius=None;self.shadow_until_s=math.inf
        # Late guard (inf: off): from this referee time, with no Evader in
        # sight, loop the centre (guard_n points on a guard_r circle) instead
        # of searching. Every direct escape converges on the origin, and an
        # Evader must be moving by ~arrival + 2 min, so late in the round the
        # centre sees more escapes than a far viewpoint. 75 s against the
        # match2d opponent league (fresh seeds 7000+, 900 matches): mean Hunter
        # wins 65 -> 79 %, worst non-fast opponent 60 -> 71 %; guarding from the
        # start 76 %, 2.5-3.5 m circles no better. Strategy tunables.
        self.guard_from_s=75.;self.guard_r=2.;self.guard_n=8;self.guard_index=None;self.guard_dir=1
        # Outward guard (laptop T3, off until the planner flips it): instead of the loop, hold stations on the
        # axes guard_out_r out, FACING OUTWARD, guard_dwell_s each, next station the way we turn. Facing +x the
        # 180 deg LiDAR sees the NE and SE flee diagonals to 12 m; the loop faced away from the run-in in the
        # CoppeliaSim 12 m escapes (planner_1208g s02/17: first sight 7 m out, 6 s before extraction).
        self.guard_outward=False;self.guard_out_r=2.;self.guard_dwell_s=4.;self.guard_at=None

        # Target stickiness (J30 on grass: ~15 ground-clutter tracks, 336 goal changes in 63 s). 0: off. A chosen
        # target is kept target_hold_s unless another is clearly better (confirmed moving while ours is not, or
        # target_closer_m nearer); unseen for up to target_lost_s it is still chased where it should be, and a track
        # within target_rejoin_m of that place is the same target under a new id.
        self.target_hold_s=0.;self.target_lost_s=.5;self.target_closer_m=2.;self.target_rejoin_m=1.
        self.target_id=None;self.target_time=-math.inf
        # cut_off guards the safe-zone entry ((0,0) for a target deep in its home zone) only for a target at least
        # this fast; track noise of a still object alone reads > 0.05 m/s.
        self.cut_min_speed=.05
        # A goal jump (> goal_jump_m) replaces the active goal at most this often (0: at once).
        self.jump_hold_s=0.

    def choose(self,o,candidates,rank):
        """The track to chase now, or None: the held target is briefly unseen, keep going where it should be."""
        best=max(candidates,key=rank)
        if self.target_hold_s<=0:return best
        held=next((t for t in candidates if t.id==self.target_id),None)
        if held is None and self.lost is not None and self.lost.id==self.target_id and o.now-self.lost.seen<self.memory_s:
            ghost=self.predicted(self.lost,o.now)
            same=min(candidates,key=lambda t:distance(t.xy,ghost.xy))
            if distance(same.xy,ghost.xy)<self.target_rejoin_m:
                held=same;self.target_id=same.id
            elif o.now-self.lost.seen<self.target_lost_s and not self.clearly_better(o,best,ghost):return None
        if held is not None and held is not best and o.now-self.target_time<self.target_hold_s and not self.clearly_better(o,best,held):
            return held
        if best.id!=self.target_id:self.target_id=best.id;self.target_time=o.now
        return best

    def clearly_better(self,o,new,old):
        moving=lambda t:math.hypot(t.vx,t.vy)>.05 and t.moving_for>=1
        if moving(new)!=moving(old):return moving(new)
        return distance(new.xy,o.pose)<distance(old.xy,o.pose)-self.target_closer_m

    def tick(self,o):
        if not inside(o.pose,0):return Decision('DONE',velocity=(0.,0.),result='out_of_bounds')
        if o.hit_confirmed:return Decision('DONE',velocity=(0.,0.),result='valid_hit')
        if o.now>=180:return Decision('DONE',velocity=(0.,0.),result='timeout_hunter_wins')
        if self.search=='shadow':self.update_map(o)
        if o.now<self.start_s:return Decision('START',velocity=(0.,0.))
        # Cinder blocks are cover to look behind, never a target to approach or
        # shoot (a parked-target first shot would otherwise waste a shot on one).
        candidates=[t for t in o.tracks if 0<=o.now-t.seen<.3 and not t.known_post and not t.grey_block and not self.on_block(t)]
        holding=bool(self.shots and o.now-self.last_shot<self.shot_wait_s)
        if not candidates:
            if holding:return Decision('SHOT_WAIT',velocity=(0.,0.))
            if self.lost is not None and o.now-self.lost.seen<self.memory_s:
                ghost=self.predicted(self.lost,o.now)
                sx,sy=self.hidden_zone[self.lost.id]
                if not (ghost.x*sx<0 and ghost.y*sy<0):
                    self.state='REACQUIRE';return self.pursue(o,ghost,'REACQUIRE')
            if self.search=='shadow' and o.now<self.shadow_until_s:
                if self.chased:
                    # It was seen and is now lost: it may be anywhere again.
                    self.map.reset();self.view=None;self.chased=False
                self.state='SEARCH';return self.shadow_search(o)
            if o.now>=self.guard_from_s:
                self.state='GUARD';return self.guard(o)
            self.state='SEARCH'
            if self.spiral is not None and not self.search_points:
                self.search_points=spiral_points(**{'start':o.pose[2],**self.spiral})
                self.search_index=0
            if not self.search_points:
                # An Ackermann arc sweeps sensors; no in-place rotation/perimeter tour.
                return Decision('SEARCH',goal=(.6,.6,math.pi/2),speed_limit=.3)
            ring=self.search_points
            if self.search_index is None:
                # Nearest viewpoint, ties (e.g. all four from the origin) broken
                # toward the one we already face: an Ackermann car's cheapest.
                def cost(i):
                    turn=abs(wrap(math.atan2(ring[i][1]-o.pose[1],ring[i][0]-o.pose[0])-o.pose[2]))
                    return distance(o.pose,ring[i])+.5*turn
                self.search_index=min(range(len(ring)),key=cost)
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
        target=self.choose(o,candidates,rank)
        if target is None:
            if holding:return Decision('SHOT_WAIT',velocity=(0.,0.))
            self.state='REACQUIRE';return self.pursue(o,self.predicted(self.lost,o.now),'REACQUIRE')
        if target.id not in self.hidden_zone and self.lost is not None and self.lost.id!=target.id:
            # A re-acquired Evader often gets a new track id, possibly already
            # in a side zone: keep the home zone it hid in, not where it is now.
            if distance(target.xy,self.predicted(self.lost,o.now).xy)<self.rejoin_m:
                self.hidden_zone[target.id]=self.hidden_zone[self.lost.id]
        self.hidden_zone.setdefault(target.id,zone(target.xy))
        self.lost=replace(target);self.chased=True;self.guard_index=None
        own=corners(o.pose,self.length,self.width)
        gap=self.shot_gap(o,own,target)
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
        return self.pursue(o,target,'INTERCEPT')

    def on_block(self,t):
        """True if a track sits on a known block footprint (+ block_margin_m)."""
        return on_block_track(t,self.blocks,self.block_margin_m,self.block_still_margin_m)

    def update_map(self,o):
        """Clear what our LiDAR sees now (5 Hz); cinder block tracks become covers."""
        if self.map is None:self.map=SearchMap(self.covers)
        off=self.sensor_offset
        sensor=(o.pose[0]+off*math.cos(o.pose[2]),o.pose[1]+off*math.sin(o.pose[2]))
        for t in o.tracks:
            # One face of a block: its centre is ~0.1 m further than the track's; standard 8 x 16 in size.
            if t.grey_block and self.map.add_cover((t.x,t.y,t.yaw,max(t.length,.41),max(t.width,.2)),viewer=sensor):
                self.view=None
        if o.now-self.map_time<.2:return
        self.map_time=o.now
        self.map.update(sensor,o.pose[2],self.sensor_range-self.search_margin_m,self.sensor_fov)

    def shadow_search(self,o):
        """Drive to the viewpoint that clears the most unknown cells per second, facing them."""
        rng=self.sensor_range-self.search_margin_m
        stale=self.view is not None and (distance(o.pose,self.view)<.6 or o.now-self.view_time>self.view_timeout_s)
        if self.view is not None and not stale and o.now-self.view_check>=1.:
            # Once a second: has the drive there already cleared what it was for?
            self.view_check=o.now
            stale=self.map.gain(self.view[:2],rng,self.map.unseen_sample(400),self.sensor_fov)[0]==0
        if self.view is None or stale:
            nv=lambda:self.map.next_view(o.pose,rng,self.intercept_speed,self.sensor_fov,max_radius=self.search_max_radius)
            self.view=nv()
            if self.view is None:   # everything seen and no Evader: it moved; start over
                self.map.reset();self.view=nv()
            self.view_time=o.now
        if self.view is None:return Decision('SEARCH',goal=(.6,.6,math.pi/2),speed_limit=.3)
        return Decision('SEARCH',goal=self.view)

    def guard(self,o):
        """Loop the centre on guard_n points of a guard_r circle, heading along it.

        The front LiDAR then sweeps every direction once a lap. Joins at the
        nearest point within 60 deg of our heading (else the least turn) and
        keeps turning the way we already face (an Ackermann car cannot turn
        round on the spot).
        """
        if self.guard_outward:return self.guard_stations(o)
        n,r=self.guard_n,self.guard_r
        pts=[(r*math.cos(2*math.pi*i/n),r*math.sin(2*math.pi*i/n)) for i in range(n)]
        if self.guard_index is None:
            a=math.atan2(o.pose[1],o.pose[0])
            self.guard_dir=1 if math.cos(wrap(o.pose[2]-(a+math.pi/2)))>=0 else -1
            turn=[abs(wrap(math.atan2(p[1]-o.pose[1],p[0]-o.pose[0])-o.pose[2])) for p in pts]
            ahead=[i for i in range(n) if turn[i]<math.pi/3 and distance(o.pose,pts[i])>.8]
            self.guard_index=(min(ahead,key=lambda i:distance(o.pose,pts[i])) if ahead
                              else min(range(n),key=lambda i:turn[i]))
        q=pts[self.guard_index%n]
        if distance(o.pose,q)<.8:
            self.guard_index+=self.guard_dir;q=pts[self.guard_index%n]
        a=math.atan2(q[1],q[0])+self.guard_dir*math.pi/2
        return Decision('GUARD',goal=(*q,a))

    def guard_stations(self,o):
        """Outward guard: 4 stations (guard_out_r, 0), (0, r), ... each faced outward along its axis; hold one
        guard_dwell_s once reached (within 0.5 m), then the next one in guard_dir order. Joins at the station
        with the least turn from our heading."""
        r=self.guard_out_r
        st=[(r*math.cos(k*math.pi/2),r*math.sin(k*math.pi/2),k*math.pi/2) for k in range(4)]
        if self.guard_index is None:
            self.guard_at=None
            self.guard_dir=1 if math.sin(wrap(o.pose[2]-math.atan2(o.pose[1],o.pose[0])))>=0 else -1
            self.guard_index=min(range(4),key=lambda k:abs(wrap(st[k][2]-o.pose[2]))+.3*distance(o.pose,st[k][:2]))
        q=st[self.guard_index%4]
        if self.guard_at is None and distance(o.pose,q[:2])<.5:
            self.guard_at=o.now
        if self.guard_at is not None and o.now-self.guard_at>=self.guard_dwell_s:
            self.guard_index+=self.guard_dir;self.guard_at=None;q=st[self.guard_index%4]
        if self.guard_at is not None:
            return Decision('GUARD',velocity=(0.,0.))
        return Decision('GUARD',goal=q)

    def shot_gap(self,o,own,target):
        x,y,yaw,L,W=target.x,target.y,target.yaw,target.length,target.width
        if self.shot_yaw_vel and math.hypot(target.vx,target.vy)>.3:
            yaw=math.atan2(target.vy,target.vx);L,W=max(L,W,.4),max(min(L,W),.25)
        if self.shot_back_m:
            d=math.hypot(x-o.pose[0],y-o.pose[1])
            if d>1e-6:x+=self.shot_back_m*(x-o.pose[0])/d;y+=self.shot_back_m*(y-o.pose[1])/d
        return exterior_gap(own,corners((x,y,yaw),L,W))

    def predicted(self,track,now):
        """Dead-reckoned copy of a lost track at `now`, kept inside the field."""
        dt=max(0.,now-track.seen);x=track.x+track.vx*dt;y=track.y+track.vy*dt
        lim=BOUND-.5;return replace(track,x=max(-lim,min(lim,x)),y=max(-lim,min(lim,y)))

    def pursue(self,o,target,state):
        """Nav2 goal toward a target (seen now, or remembered while lost)."""
        speed=math.hypot(target.vx,target.vy)
        if speed>self.close_min_speed and self.close_m>0:
            gap=exterior_gap(corners(o.pose,self.length,self.width),corners((*target.xy,target.yaw),target.length,target.width))
            if gap<self.close_m:
                if self.goal is not None and o.now-self.goal_time<self.close_replan_s:
                    return Decision(state,goal=self.goal,speed_limit=self.speed)
                lead_s=self.close_lead_s
                if lead_s<0:
                    # Earliest point on its line we can be within shot reach of
                    # (centre distance: half lengths + 0.3 m), capped at 2 s.
                    reach=(self.length+target.length)/2+.3;lead_s=2.
                    for i in range(1,41):
                        t=i*.05
                        if math.hypot(target.x+target.vx*t-o.pose[0],target.y+target.vy*t-o.pose[1])<=self.intercept_speed*t+reach:
                            lead_s=t;break
                lead=(target.x+target.vx*lead_s,target.y+target.vy*lead_s)
                heading=math.atan2(lead[1]-o.pose[1],lead[0]-o.pose[0])
                relative=heading-target.yaw
                support=(abs(math.cos(relative))*target.length+abs(math.sin(relative))*target.width)/2
                stand_off=self.length/2+support+.05
                goal=(lead[0]-stand_off*math.cos(heading),lead[1]-stand_off*math.sin(heading),heading)
                bx,by=target.x-o.pose[0],target.y-o.pose[1];bd=max(1e-6,math.hypot(bx,by))
                tail=speed>=self.tail_min_speed and (target.vx*bx+target.vy*by)/(speed*bd)>=self.tail_cos
                if self.close_goal_min_m>0 and tail:
                    # Nav2 slows toward its goal: a goal just ahead of us in a
                    # tail chase brakes us below the Evader's speed. Slide it on
                    # along the Evader's motion (cells it has not reached yet)
                    # until it is close_goal_min_m away; shots go by gap anyway.
                    ux,uy=target.vx/speed,target.vy/speed;gx,gy=goal[0],goal[1];k=0
                    while distance(o.pose,(gx,gy))<self.close_goal_min_m and k<30 and inside((gx+.1*ux,gy+.1*uy),.6):
                        gx+=.1*ux;gy+=.1*uy;k+=1
                    goal=(gx,gy,math.atan2(gy-o.pose[1],gx-o.pose[0]))
                self.goal=goal;self.goal_time=o.now
                return Decision(state,goal=goal,speed_limit=self.speed)
        cut=self.cut_off(o.pose,target,self.hidden_zone[target.id])
        if cut is not None:return Decision(state,goal=self.steady(cut,o.now,heading=False),speed_limit=self.speed)
        if math.hypot(target.vx,target.vy)<=.05:
            return Decision(state,goal=self.steady(self.centreline_side(o.pose,target),o.now),speed_limit=self.speed)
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
        return Decision(state,goal=self.steady(goal,o.now),speed_limit=self.speed)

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
        if speed<=self.cut_min_speed or to_entry<.3:return None
        # Sideways motion (e.g. along y=4 through a side zone) still ends at
        # an axis crossing: only a target clearly moving away is led instead.
        # No extrapolation of a sideways runner's crossing: it turns when it
        # chooses, and predicting 3 m ahead sent the Hunter the wrong way
        # (side_fast 0/4 with it, 3/3 without). The 2 s goal hold limits churn.
        away=(target.vx*(entry[0]-target.x)+target.vy*(entry[1]-target.y))<-.05*speed*to_entry
        if away and not self.guard_away:return None
        if away:speed=self.evader_speed
        point=None if away else self.earliest_on_track(pose,target,home)
        if point is None:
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

    def earliest_on_track(self,pose,target,home):
        """First point on the Evader's current line of travel we reach before it.

        Meet it as early as possible instead of guarding its safe-zone entry:
        a run up the side of the field (hunter_demo_post_hide) is met on that
        side, not at the centre 15 s later. The line is trusted only up to the
        next axis it still has to cross (it may turn there), and only if it
        gets there within the horizon: a runner parallel to that axis
        (hunter_flee_mirror_fast along y=4) is not chased ahead; None then,
        and cut_off guards the entry path instead.
        """
        sx,sy=home;points=[]
        for i in range(1,int(self.horizon_s/.1)+1):
            t=i*.1;q=(target.x+target.vx*t,target.y+target.vy*t)
            if not inside(q):return None
            if (target.x*sx>0 and q[0]*sx<=0) or (target.y*sy>0 and q[1]*sy<=0):break
            points.append((t,q))
        else:return None
        for t,q in points:
            if max(0.,distance(pose,q)-self.reach_m)/self.intercept_speed+self.replan_s<=t:return q
        return None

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
            if now-self.goal_time<(self.goal_hold_s if moved<self.goal_jump_m else self.jump_hold_s):return last
        self.goal=goal;self.goal_time=now;return goal
