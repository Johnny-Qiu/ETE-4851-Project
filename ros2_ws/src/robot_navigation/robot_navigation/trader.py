"""Event 4 Trading Post strategy core. See event_common.py for shared types and geometry."""
from dataclasses import replace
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
PRESTAGE_HEADING_SIMPLE_RAD=.8  # controller:=simple: >= goal_follower FollowerConfig.yaw_tol (0.6). At 0.35 the follower called
                             # the prestage reached, event_node re-sent it, and the follower's re-sent-goal rule backed up
                             # 0.6 m 2.2-2.7 m from staging on every leg (trader2d realcar car mode 0 -> 14/20, 2026-12-08).
                             # At 0.6 the follower still arrived > 0.6 rad off at a corner prestage and backed up once
                             # (its own yaw retry); 0.8 switches to staging before that: car 14 -> 18/20 seeds 0-19,
                             # 12 -> 20/20 seeds 20-39, car_drift4 13 -> 15, car_stall20+floor 9 -> 20 (laptop 2026-12-09)
PRESTAGE_TIMEOUT_S=30.       # S1 route-to-capture took 22.6 s (pass) / 57.2 s (fail): after 30 s fall back to the
                             # direct staging goal (the previous behaviour), so the waypoint can never strand the car
PRESTAGE_SKIP_M=1.           # already within 1 m of staging (REALIGN, a start at staging): go straight to staging
FINAL_APPROACH_SPEED_MPS=.5  # run-in speed cap after the waypoint; S1 seed 1 reached staging at 0.99 m/s and shunted
# No post fit at staging (2026-12-09, trader2d realcar car_safe seed 11: map pose 1.9 m off, the car believed it was at
# staging, no post in view, DOCK_WAIT_PERCEPTION until the heat ended). After PERCEPTION_WAIT_S without a fresh tag in
# DOCK or STAGE_STOP: 1st time back out to the prestage waypoint and run in again; 2nd time move the post to the back
# of the order (other posts' fits may correct the pose); after that skip it. Tags flicker for < 1 s in normal docking.
# TradingPost(perception_wait_s=None) = wait forever (the behaviour before).
PERCEPTION_WAIT_S=6.
# Blind dock (TRADER_BLIND_DOCK=1, 2026-12-11, Johnny; default off). Event 4 08:14 run: no post fit at staging for 12 s,
# then the car drove ~0.65 m straight into post_1's pocket by itself and the LiDAR safety stop held it 2-7 cm from the
# back wall = front wheels inside, a perfect physical dock, but no beep (the Trader never knew). With this on, the first
# PERCEPTION_WAIT_S timeout at a post, if the car is near staging and facing the post, creeps dead straight in at
# DOCK_MPS (no steering; travel from wheel speed, not the map); once base_node's LiDAR reflex has held it for BLIND_DOCK_HOLD_S after at least
# BLIND_DOCK_MIN_M of travel it beeps (= at the back wall) and undocks as after any trade. Stopped earlier, or no wall
# within BLIND_DOCK_MAX_M: no beep, back out, then the normal timeout steps. Needs the LiDAR safety stop ON (T1).
BLIND_DOCK_STAGE_M=.35       # car centre within this of staging...
BLIND_DOCK_YAW_RAD=.30       # ...and heading within 17 deg of the post's staging yaw
BLIND_DOCK_MIN_M=.45         # staging -> opening is 0.80 m (centre): a stop before 0.45 m is not the back wall
BLIND_DOCK_MAX_M=1.0         # nose reaches the back wall at ~0.80 m; no wall by 1.0 m = no post there
BLIND_DOCK_HOLD_S=.5         # the reflex must hold the car this long (not a flicker)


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
# Other robots on the field (heat 2 has three). Seen as tracks; the occupied flag comes from a track at the opening.
# A robot docked at our next post leaves within seconds. Skipping ahead puts us at the post it goes to next (it
# then drives into us while we dock), so first wait beside the docking lane, out of its way, for up to
# OCCUPIED_WAIT_S; only then reorder (or, at the last post, the agreed blocked-post attempt).
OCCUPIED_WAIT_S=25.          # 0 = the previous immediate REORDER
LANE_BUSY_M=.9               # a robot this close to the docking lane (opening to staging + 0.5 m) still blocks it
WAIT_HERE_LANE_M=1.2         # wait where we are when at least this far from the run-in and no robot is heading
WAIT_HERE_CLEAR_M=1.0        # within this of us in the next INCOMING_S/2; else step aside / go to the holding point
RUN_IN_M=2.5                 # the run-in other robots use: opening to staging + this (our prestage is 2 m out). Waiting
                             # on it at the prestage point put us in an arriving robot's path (native traffic, post_1)
ASIDE_NEAR_M=3.5             # within this of staging, leave the run-in with a pivot + forward drive (open loop, no
ASIDE_SPEED_MPS=.25          # forward arc, no reversing; Nav2 backed 0.4 m 2.1 m from staging there) instead of a Nav2 hold goal
RESUME_CLEAR_S=1.             # once waiting, the lane must stay free this long before we go (tracks flicker)
INCOMING_S=3.                # a moving robot predicted (constant velocity) to reach the lane within this time counts too
                             # (8 -> 3 s 12-11, Johnny: be less conservative, few robots dock; grass tracks false-fired it)
BUSY_CONFIRM_S=1.            # a track must keep the lane busy this long before the Trader waits (grass flicker, 12-11)
SELF_IGNORE_M=1.3            # tracks this close to OUR car never make a post busy: nose dip under throttle puts the tilted LiDAR
                             # plane into the grass ~1 m ahead (J45 03:25 12-11). The base reflex (raw /scan) still stops for real ones
MAX_ROBOT_MPS=2.             # tracks faster than any robot (grass clutter swapping blobs: 3.4 m/s on the car 12-11) never block a post
DOCK_MPS=.14                 # dock creep (was .08; Johnny 12-11: the grass throttle floor moves the car at ~0.13 anyway).
                             # base_node safety_creep_mps must be >= this (Friday T1: 0.15) or the reflex stops ~0.10 m out
DOCK_MAX_WZ=.33              # same max curvature as before (0.19 rad/s at 0.08 m/s = 2.4 /m)
DOCK_START_M=.20             # start DOCK within this of staging (was .12) and...
DOCK_START_YAW_RAD=.20       # ...this heading error (was .06 = 3.4 deg; Johnny 12-11: 15.8 deg lock steers the rest out in the
                             # dock creep; at .06 the car shunted at staging for 17 s, J45 03:45)
TAG_NOSE_M=.17               # post_fit nose_offset: car centre -> nose (the tags' back_wall_distance is from here)
BEEP_MIN_M=.04               # hand-push calibration 12-11: the fit reads 0.5-1.5 cm long straight, ~5 cm at the nose corner
                             # when angled 17 deg -> 0.04 keeps the real corner gap >= ~0
BEEP_MAX_M=.12               # beep window 0.03-0.12 m nose to back wall (was 0.07): the rule is two wheels inside the 0.203 m
                             # pocket; nose 0.17 m / front axle 0.1125 m ahead of centre -> front wheels inside below ~0.146 m.
                             # The base reflex (creep) stops ~0.10 m out, which now beeps (J45 12-11)
DOCK_INNER_LATERAL_M=.08     # inside 0.35 m: keep creeping (steer) up to this lateral error / yaw instead of REALIGN, which
DOCK_INNER_YAW_RAD=.25       # sent a forward-only Nav2 goal BEHIND the car and drove it up the back wall (J45 12-11); was .04 / .12
HOLD_OUT_M=3.2               # holding point: this far out along the post axis from staging (past the 2 m prestage)...
HOLD_SIDE_M=.9               # ...this far to the side we came from, already facing the post, so the run-in that
                             # follows is forward (a side hold facing staging cost 2.6-3.4 m of Nav2 reversing in 2D)
# Direct moves (undock, departure) are open loop: Nav2's costmap does not guard them. Hold still while the swept
# footprint over YIELD_HORIZON_S would close to within YIELD_GAP_M of a robot's predicted footprint.
YIELD_HORIZON_S=1.2
YIELD_GAP_M=.15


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


# rear_hold_s (2026-12-10, Johnny 04:40; TRADER_REAR_HOLD_S, default 0 = off): reverse moves are blind (front-only LiDAR,
# base_node caps reverse at 0.4 m/s; the undock yields only to robots the LiDAR tracks predict behind it). With the rear
# camera detector, a robot closer than REAR_HOLD_M behind holds an open-loop reverse (UNDOCK and any other negative
# velocity). Planner 2026-12-10 (06:10 fault rule: backing into a robot is always our fault; stuck costs a heat, a touch
# is a DQ): it holds for as long as a robot is within REAR_HOLD_M behind and never reverses toward it. trader2d A/B: a
# creep after the hold touched the robot that never leaves in 19/20 heats at a 0.15 m AND a 0.30 m minimum gap (the
# 0.08 request is floored to 0.216 m/s on grass and the 2 Hz camera reads up to 0.5 s late), so the creep is gone.
# rear_hold_s (TRADER_REAR_HOLD_S, any value > 0) only switches it on. No fresh detector output
# (Observation.rear_robot_m None) = today's behaviour; once a hold started it needs REAR_CLEAR_S of clear rear.
REAR_HOLD_M=.6
REAR_CLEAR_S=1.2   # once a hold started, the rear must read clear (or no detection) this long: one missed frame is not 'gone'


def rear_hold_setting():
    value=os.environ.get('TRADER_REAR_HOLD_S','').strip().lower()
    return 0. if value in ('','off','0','none','false') else float(value)


# cross_yield (2026-12-10, Johnny; TRADER_CROSS_YIELD, default off): on routed legs nothing reacts to a robot crossing into
# our side (the base reflex guards only the corridor ahead). With it on, predict both footprints over CROSS_HORIZON_S
# (us: current speed and turn rate; held: straight on at the leg's speed; the robot: a unicycle, all rivals are differential
# drive: it moves along its heading = its velocity direction, at constant speed and turn rate). A gap under CROSS_GAP_M that
# is closing = brake and hold until the prediction has been clear for CROSS_CLEAR_S. Always brakes, also when we might
# clear the point first (Johnny 06:10: we are not at fault when we visibly stopped). Never stuck: at most CROSS_HOLD_S per
# hold, then carry on and ignore it until it has been clear for CROSS_CLEAR_S. Only robots crossing our heading at 30-150
# deg count: braking for one behind us invites the hit, and braking for oncoming ones too got us hit more (smoke bench).
# CROSS_MIN_MPS and CROSS_MOVING_S (tracker moving_for) keep out standing robots and fresh or jittering grass clutter.
CROSS_HORIZON_S=2.5
CROSS_GAP_M=.30
CROSS_HOLD_S=4.
CROSS_CLEAR_S=.4
CROSS_MIN_MPS=.25
CROSS_MOVING_S=.5
CROSS_ANGLE_RAD=math.radians(30)
# ... and its mean heading over the last CROSS_TURN_FIT_S must already be this far from along our line: heading noise read as
# a turn made oncoming robots look like crossers (bench v1 2026-12-10: held for head-on rivals, moved the meeting).
CROSS_MEAN_RAD=math.radians(20)


# Turn rate: least-squares slope of the track's velocity direction over CROSS_TURN_FIT_S; below CROSS_TURN_MIN = straight.
CROSS_TURN_FIT_S=1.
CROSS_TURN_MIN=.3
CROSS_TURN_MAX=1.


def cross_yield_setting():
    """TRADER_CROSS_YIELD=1 turns cross_yield on (default off)."""
    return os.environ.get('TRADER_CROSS_YIELD','').strip().lower() in ('1','on','true','yes')


def turn_rate(history):
    """rad/s from [(t, heading)] with unwrapped headings; 0 for a short or nearly straight history."""
    if len(history)<4 or history[-1][0]-history[0][0]<.6*CROSS_TURN_FIT_S:return 0.
    n=len(history);mt=sum(t for t,_ in history)/n;mh=sum(h for _,h in history)/n
    w=sum((t-mt)*(h-mh) for t,h in history)/sum((t-mt)**2 for t,_ in history)
    return 0. if abs(w)<CROSS_TURN_MIN else max(-CROSS_TURN_MAX,min(CROSS_TURN_MAX,w))


def min_request_setting():
    """TRADER_MIN_REQUEST (m/s): raise every nonzero open-loop speed request (curvature kept) and every Nav2 /
    follower speed limit below it to it. Off by
    default. For a car whose 15 % minimum throttle stalls on grass (DOCK asks 0.08 m/s and would never move): 0.25
    (trader2d realcar car_stall20 0/20 -> 17/20 passed, 20/20 four trades, 2026-12-08; J35 decides)."""
    value=os.environ.get('TRADER_MIN_REQUEST','').strip().lower()
    if value in ('','off','0','none','false'):return 0.
    return float(value)


# must_complete (2026-12-09, Johnny: all four trades before we exit; default OFF): at the last post an occupied post
# never ends in ATTEMPTED + exit (keep waiting beside the lane), and a perception-skipped post is re-queued once, while
# the clock leaves the exit time. Heat length is not known: without time_limit we keep trying until MUST_COMPLETE_UNTIL_S.
MUST_COMPLETE_UNTIL_S=300.
# wait_estimate (2026-12-09, Johnny: a fixed 25 s is too long; default OFF): wait for a busy post only while the
# occupant's expected remaining time is below the extra cost of reordering (plan_posts' travel model: this post
# moved to the end vs done now), never past occupied_wait_s. OTHER_TRADE_S = another robot's time from staging to
# back at staging: the scripted trader2d / E4N rival (trader_traffic.dumb_trader) takes 0.81 m in at 0.12 m/s
# 6.7 s + 1.5 s beep + 3.2 s out at 0.25 m/s + ~1 s pivot = ~12.5 s; a real team is likely slower.
OTHER_TRADE_S=12.5
# last_post_race (2026-12-09, Johnny: beat a slower robot to the last post, dock, exit first; default OFF): at the last
# post, a robot only heading for the lane does not make us wait when we reach staging RACE_MARGIN_S before it
# (straight line at our speed vs its track speed); an occupied last post never ends in ATTEMPTED + exit while the
# clock leaves the exit time (as must_complete), we keep waiting beside the lane instead.
RACE_MARGIN_S=3.
# wait_clear_m (2026-12-09, yield-lane class; default ON 3.0 m since 2026-12-10, None = off): while another robot is in our post's pocket or lane
# it will reverse out to staging and drive off to its next post. Waiting beside the lane within this of staging put
# us on that path (trader2d fri traffic: 19 of 22 YIELD contacts, the rival leaving the shared first post at ~32 s;
# E4N s20261201 r3 / s20261202 r2), so wait at the hold point (HOLD_OUT_M out, ~3.3 m) instead.


WAIT_CLEAR_M=3.   # Friday default (Johnny 2026-12-10 00:30): trader2d fri traffic struck runs 35 -> 16, passed 78 -> 80


def wait_clear_setting():
    """TRADER_WAIT_CLEAR=<m> sets wait_clear_m; unset = WAIT_CLEAR_M (3.0, on); off/0 = the previous behaviour."""
    value=os.environ.get('TRADER_WAIT_CLEAR','').strip().lower()
    if value=='':return WAIT_CLEAR_M
    return None if value in ('off','0','none','false') else float(value)


# blocked_close (2026-12-10, Johnny 04:40 "robot stuck in a post: go close, beep, move on"; default OFF = None): the
# blocked-post attempt needs our box within ATTEMPT_GAP_M of the robot, but an occupied post's goal is staging, and with
# a robot docked in the pocket staging is ~0.49 m from it (trader2d stuck-post bench: the car parked at staging until the
# 450 s timeout). When on, at staging we creep straight in at this speed and beep at ATTEMPT_GAP_M or at the first
# safety-reflex stop (blocked_for > 0), whichever comes first (BLOCKED_CLOSE_S backstop). We hold still through the beep
# and then leave as after a trade (UNDOCK reverse -> UNDOCK_STOP -> DEPART_TURN / PULL / ALIGN -> Nav2): a plain EXIT
# goal from there, nose toward the post, drove the forward-only follower into the reflex stop for the rest of the heat.
ATTEMPT_GAP_M=.35
BLOCKED_CLOSE_S=4.
BLOCKED_CLOSE_STAGE_M=.3     # start the creep only this close to staging (else Nav2 takes us to staging first)
# close-early (2026-12-10, Johnny: "a robot stuck in a post and not moving after a certain time: go close, beep, move
# on"; part of blocked_close): at ANY post, when the occupied wait ends and the robot in the opening has not moved more
# than STUCK_MOVE_M for STUCK_S, make the attempt right then instead of REORDER, and go on to the next post. Before, the
# attempt only came once that post was the last one (beep ~234 s median in the stuck-post bench: after the 3:00 heat).
# A robot that moves keeps today's reorder.
STUCK_S=20.
STUCK_MOVE_M=.1
STUCK_LOST_S=2.              # the blocker may drop out of the tracks this long before its stillness clock restarts


def blocked_close_setting():
    """TRADER_BLOCKED_CLOSE=<m/s> turns blocked_close on (e.g. 0.1; default off)."""
    value=os.environ.get('TRADER_BLOCKED_CLOSE','').strip().lower()
    return None if value in ('','off','0','none','false') else float(value)


# exit_by (2026-12-10, Event 4 heat 3:00; default OFF = None): the car's Trader did not know the heat length (event_node
# passes no time_limit) and kept docking: trader2d fri traffic heats exit at ~201 s median, after the 3:00 limit (not a
# finish). With exit_by_s set (referee seconds since GO, = Observation.now), before each next post (GO_TO_POST /
# STAGE_STOP, waits included) the Trader estimates now + drive to that staging + one trade (TRADE_CYCLE_S: staging ->
# departure complete) + staging -> nearest exit, at EXIT_SPEED_FRACTION of its speed; past exit_by_s - EXIT_BY_MARGIN_S
# it skips the remaining posts and exits (score = time + unvisited x penalty: an exit with 3 trades scores, no exit
# does not). A dock already started is finished.
TRADE_CYCLE_S=18.
EXIT_SPEED_FRACTION=.7
EXIT_BY_MARGIN_S=5.
# ...decided only while farther than this from the next post's opening: near it the car faces into the post, and an
# EXIT goal behind it drove the forward-only follower into the post walls and the reflex stop for good (trader2d
# fri_real TRADER_PRESTAGE=1.5 seed 12, 2026-12-10: exit decided at staging of post_1, parked 300 s). Inside it the
# trade is finished (the estimate is conservative) and the exit follows from the departure, which turns away.
EXIT_BY_COMMIT_M=2.5
# ...and the trade time it adds is the car's own: the mean of this heat's measured cycles (first STAGE_STOP of a post ->
# DEPART_COMPLETE), never below TRADE_CYCLE_S nor above TRADE_CYCLE_MAX_S; before the first cycle ends,
# TRADE_CYCLE_FIRST_S. CoppeliaSim E4N (James 2026-12-10, 10 heats): cycles 25.5-26 s against the fixed 18 s, so heat 02
# took its 3rd post and crossed the boundary at 180.4 s (no finish). The grass dock is probably as slow (planner 13:35).
TRADE_CYCLE_FIRST_S=26.
TRADE_CYCLE_MAX_S=40.


def exit_by_setting():
    """TRADER_EXIT_BY=<s> sets exit_by_s (e.g. 180 for the 3:00 heat; default off)."""
    value=os.environ.get('TRADER_EXIT_BY','').strip().lower()
    return None if value in ('','off','0','none','false') else float(value)


def last_post_race_setting():
    """TRADER_LAST_POST_RACE=1 turns last_post_race on (default off)."""
    return os.environ.get('TRADER_LAST_POST_RACE','').strip().lower() in ('1','on','true','yes')


def wait_estimate_setting():
    """TRADER_WAIT_ESTIMATE=1 turns wait_estimate on (default off)."""
    return os.environ.get('TRADER_WAIT_ESTIMATE','').strip().lower() in ('1','on','true','yes')
MUST_COMPLETE_EXIT_MARGIN_S=10.


def blind_dock_setting():
    """TRADER_BLIND_DOCK=1: straight-in dock + beep at the LiDAR stop when no post fit comes at staging (see above)."""
    return os.environ.get('TRADER_BLIND_DOCK','').strip().lower() in ('1','on','true','yes')


def near_beep_setting():
    """TRADER_NEAR_BEEP_M=1.5: beep + count a post once within this of its opening, no dock (Johnny 12-11). Unset = off."""
    try:
        v = float(os.environ.get('TRADER_NEAR_BEEP_M', '') or 0)
    except ValueError:
        v = 0.
    return v if v > 0 else None


def no_reorder_setting():
    """TRADER_NO_REORDER=1 (2026-12-11, Johnny; default off): never move the current post to the back of the order
    (one-post drills: a REORDER drove the car off to posts that are not there). Waits still give up after
    occupied_wait_s, then the Trader goes on with the same post."""
    return os.environ.get('TRADER_NO_REORDER','').strip().lower() in ('1','on','true','yes')


def busy_log_setting():
    """TRADER_LOG_BUSY=1 (2026-12-11; default off): print why the lane counts as busy (which track, where, how fast)
    each time that reason changes. Car debugging of false 'post occupied' waits."""
    return os.environ.get('TRADER_LOG_BUSY','').strip().lower() in ('1','on','true','yes')


def must_complete_setting():
    """TRADER_MUST_COMPLETE=1 turns must_complete on (default off)."""
    return os.environ.get('TRADER_MUST_COMPLETE','').strip().lower() in ('1','on','true','yes')


def prestage_setting():
    """Default OFF since 2026-12-11 00:35 (Johnny: remove Nisarg's pre-staging strategy, dc0ea24, from the robot):
    the Trader drives straight to staging. TRADER_PRESTAGE=<metres> (e.g. 2.0) brings the waypoint back."""
    value=os.environ.get('TRADER_PRESTAGE','').strip().lower()
    if value in ('','off','0','none','false'):return None
    return float(value)


class TradingPost:
    def __init__(self,base,posts,wheelbase=.225,track=.195,speed=1.,time_limit=None,missed_penalty=None,departure_policy=None,
                 prestage_distance_m='default',obstacles=(),occupied_wait_s=OCCUPIED_WAIT_S,
                 prestage_heading_rad=PRESTAGE_HEADING_RAD,min_request_mps='default',rear_hold_s='default',perception_wait_s=PERCEPTION_WAIT_S,
                 must_complete='default',must_complete_until_s=MUST_COMPLETE_UNTIL_S,wait_estimate='default',
                 other_trade_s=OTHER_TRADE_S,last_post_race='default',wait_clear_m='default',
                 blocked_close='default',cross_yield='default',exit_by_s='default'):
        self.posts={p['id']:p for p in posts};self.estimate,self.order=plan_posts(base,posts,speed)
        self.wheelbase=wheelbase;self.track=track;self.speed=speed
        self.state='GO_TO_POST';self.visited=set();self.attempted=set();self.undock_start=None
        self.blocked_close=blocked_close_setting() if blocked_close=='default' else blocked_close;self.close_since=None
        self.exit_by_s=exit_by_setting() if exit_by_s=='default' else exit_by_s;self.late_skips=0
        self.cycle_start=None;self.cycles=[]
        self.blocker=None;self.early_attempts=0;self.early_post=None   # [post, ref xy, since, last seen] of the robot in our next post's opening
        self.time_limit=time_limit;self.missed_penalty=missed_penalty;self.trade_until=None
        self.skipped=set()
        self.departure_policy=departure_policy;self.stop_since=None;self.departure_turn_start=None;self.departure_direction=1
        self.departure_destination=None;self.departure_pull_start=None
        self.prestage_distance_m=prestage_setting() if prestage_distance_m=='default' else prestage_distance_m
        if self.prestage_distance_m is not None and not (math.isfinite(self.prestage_distance_m) and self.prestage_distance_m>0):
            raise ValueError('prestage distance must be positive, or None for direct staging')
        self.prestage_post=None;self.prestage_since=None;self.prestage_cleared=None
        self.prestage_heading_rad=prestage_heading_rad
        self.min_request_mps=min_request_setting() if min_request_mps=='default' else float(min_request_mps or 0.)
        self.rear_hold_s=rear_hold_setting() if rear_hold_s=='default' else float(rear_hold_s or 0.)
        self.rear_hold_since=None;self.rear_timed_out=False;self.rear_clear_since=None;self.rear_holds=0;self.rear_hold_timeouts=0
        # Known blocks (cx, cy, yaw, length, width); the footprint is checked as a disk (conservative at any heading).
        self.obstacles=[tuple(float(v) for v in b[:5]) for b in obstacles]
        self.body_radius=departure_policy['footprint_radius_m'] if departure_policy else BODY_RADIUS_M
        self.prestage_distances={};self.departure_flipped=False
        self.occupied_wait_s=occupied_wait_s;self.wait_post=None;self.wait_since=None;self.lane_free_since=None
        self.aside_target=None;self.aside_done=False
        self.perception_wait_s=perception_wait_s;self.perception_wait_since=None;self.perception_timeouts={};self.force_prestage=None;self.missed=set()
        self.must_complete=must_complete_setting() if must_complete=='default' else bool(must_complete)
        self.near_beep_m=near_beep_setting();self.blind_dock=blind_dock_setting();self.blind_tried=set();self.blind_start=None;self.blind_t=0.;self.blind_went=self.blind_back=0.;self.no_reorder=no_reorder_setting();self.log_busy=busy_log_setting();self.busy_why=None
        self.must_complete_until_s=must_complete_until_s;self.requeued=set();self.must_complete_waits=0
        self.wait_estimate=wait_estimate_setting() if wait_estimate=='default' else bool(wait_estimate)
        self.other_trade_s=other_trade_s;self.lane_robot_since=None;self.busy_since=None;self.wait_gave_up=0
        self.last_post_race=last_post_race_setting() if last_post_race=='default' else bool(last_post_race);self.races=0
        self.wait_clear_m=wait_clear_setting() if wait_clear_m=='default' else wait_clear_m
        self.cross_yield=cross_yield_setting() if cross_yield=='default' else bool(cross_yield);self.cross_heading={}
        self.cross_since=None;self.cross_clear_since=None;self.cross_timed_out=False;self.cross_holds=0;self.cross_timeouts=0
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

    def trade_cycle_s(self):
        """exit_by: one trade's time: max(TRADE_CYCLE_S, this heat's mean measured cycle); TRADE_CYCLE_FIRST_S before one ends."""
        if not self.cycles:return TRADE_CYCLE_FIRST_S
        return min(max(TRADE_CYCLE_S,sum(self.cycles)/len(self.cycles)),TRADE_CYCLE_MAX_S)

    def too_late(self,o):
        """exit_by: one more trade at order[0] and the exit from there would end after exit_by_s - EXIT_BY_MARGIN_S."""
        staging=self.posts[self.order[0]]['staging'];v=max(self.speed*EXIT_SPEED_FRACTION,.1)
        finish=(o.now+distance(o.pose,staging)/v+self.trade_cycle_s()
                +distance(staging,self.exit_goal(tuple(staging)))/v)
        return finish>self.exit_by_s-EXIT_BY_MARGIN_S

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
            if self.force_prestage==pid:self.prestage_cleared=None
            elif at_stage<=PRESTAGE_SKIP_M or self.prestage_pose(post) is None:self.prestage_cleared=pid
        if self.prestage_cleared!=pid:
            waypoint=self.prestage_pose(post)
            reached=distance(o.pose,waypoint)<=PRESTAGE_CAPTURE_M and abs(wrap(o.pose[2]-post['yaw']))<=self.prestage_heading_rad
            if reached or o.now-self.prestage_since>PRESTAGE_TIMEOUT_S:
                self.prestage_cleared=pid;self.force_prestage=None
            else:
                # Same state name, so audits and replays that key on GO_TO_POST are unchanged.
                return Decision('GO_TO_POST',goal=waypoint,speed_limit=self.speed,goal_checker='staging_goal_checker',result='prestage')
        return Decision('GO_TO_POST',goal=staging,speed_limit=.2 if at_stage<.5 else min(self.speed,FINAL_APPROACH_SPEED_MPS),
                        goal_checker='staging_goal_checker')

    def lane_busy(self,o,post,occupied,incoming_only=False):
        """Our next post's pocket or docking lane is taken by another robot, or one is about to drive into it
        (grey blocks and posts are not robots). incoming_only: only robots predicted to arrive, not ones already in
        the lane end we stand in (at staging the lane's outer end is ours)."""
        if occupied:return self._busy(o,'occupied flag from the game adapter (track in the pocket)')
        ox,oy=post['opening'];nx,ny=post['outward'];length=distance(post['opening'],post['staging'])+.5
        def near(x,y):
            s=max(0.,min(length,(x-ox)*nx+(y-oy)*ny))
            return distance((x,y),(ox+nx*s,oy+ny*s))<LANE_BUSY_M
        for t in o.tracks:
            if t.known_post or t.grey_block or math.hypot(t.vx,t.vy)>MAX_ROBOT_MPS or distance((t.x,t.y),o.pose)<SELF_IGNORE_M:continue
            if near(t.x,t.y):
                if not incoming_only:return self._busy(o,f'track {t.id} IN the lane at ({t.x:.2f},{t.y:.2f}), {math.hypot(t.vx,t.vy):.2f} m/s, {t.length:.2f}x{t.width:.2f} m')
                continue
            if math.hypot(t.vx,t.vy)>.1 and any(near(t.x+t.vx*k*.5,t.y+t.vy*k*.5) for k in range(1,int(INCOMING_S/.5)+1)):
                return self._busy(o,f'track {t.id} INCOMING from ({t.x:.2f},{t.y:.2f}) at ({t.vx:+.2f},{t.vy:+.2f}) m/s, {t.length:.2f}x{t.width:.2f} m')
        if self.log_busy and self.busy_why is not None:
            print(f'[trader busy] t={o.now:.1f} lane clear again', flush=True);self.busy_why=None
        return False

    def _busy(self,o,why):
        """lane_busy's True, printed (TRADER_LOG_BUSY) when the reason changes."""
        if self.log_busy:
            key=why.split(' at ')[0].split(' from ')[0]
            if key!=self.busy_why:
                print(f'[trader busy] t={o.now:.1f} us ({o.pose[0]:.2f},{o.pose[1]:.2f}): {why}',flush=True);self.busy_why=key
        return True

    def run_in_gap(self,xy,post):
        """Distance from xy to the run-in segment (opening to staging + RUN_IN_M)."""
        ox,oy=post['opening'];nx,ny=post['outward'];length=distance(post['opening'],post['staging'])+RUN_IN_M
        s=max(0.,min(length,(xy[0]-ox)*nx+(xy[1]-oy)*ny))
        return distance(xy,(ox+nx*s,oy+ny*s))

    def robot_comes_near(self,o,xy,radius):
        return any(distance(xy,(t.x+t.vx*k*.5,t.y+t.vy*k*.5))<radius
                   for t in o.tracks if not (t.known_post or t.grey_block) for k in range(int(INCOMING_S)+1))

    def wait_here(self,o,post):
        """Stand still to wait: we are off the run-in and no robot is predicted to come near us."""
        return self.run_in_gap(o.pose,post)>=WAIT_HERE_LANE_M and not self.robot_comes_near(o,o.pose,WAIT_HERE_CLEAR_M)

    def aside_point(self,o,post):
        """Where to step off the run-in: abeam of us, WAIT_HERE_LANE_M + 0.2 m off the axis, on the side whose
        point stays farthest from every robot's predicted path; clear of known blocks and the field edge."""
        ox,oy=post['opening'];nx,ny=post['outward'];x,y=o.pose[:2]
        s=max(distance(post['opening'],post['staging']),(x-ox)*nx+(y-oy)*ny)
        lateral=-(x-ox)*ny+(y-oy)*nx;off=WAIT_HERE_LANE_M+.2
        # moving robots decide the side (one docked at the post is the same distance from both)
        robots=[t for t in o.tracks if not (t.known_post or t.grey_block) and math.hypot(t.vx,t.vy)>.1]
        best=None
        for sgn in (1 if lateral>=0 else -1,-1 if lateral>=0 else 1):
            p=(ox+nx*s-ny*sgn*off,oy+ny*s+nx*sgn*off)
            if max(abs(p[0]),abs(p[1]))>BOUND-.6 or self.clearance([(*p,0.)])<PRESTAGE_CLEARANCE_M:continue
            room=min((distance(p,(t.x+t.vx*k*.5,t.y+t.vy*k*.5)) for t in robots for k in range(int(INCOMING_S)+1)),default=math.inf)
            if best is None or room>best[0]+.5:best=(room,p)
        return best[1] if best else None

    def step_aside(self,o,post):
        """Open-loop exit from the run-in: a forward arc at our turning radius toward the aside point (the car
        cannot pivot in place), then straight. None when done."""
        if self.aside_target is None and not self.aside_done:self.aside_target=self.aside_point(o,post)
        if self.aside_target is None:return None
        x,y,yaw=o.pose;tx,ty=self.aside_target
        if distance((x,y),(tx,ty))<.15 or self.run_in_gap((x,y),post)>=WAIT_HERE_LANE_M:
            self.aside_target=None;self.aside_done=True;return None
        err=wrap(math.atan2(ty-y,tx-x)-yaw)
        radius=self.departure_policy['turn_radius_m'] if self.departure_policy else .6
        curvature=max(-1/radius,min(1/radius,3.*err))
        return (ASIDE_SPEED_MPS,ASIDE_SPEED_MPS*curvature)

    def hold_pose(self,o,post):
        """Wait point out past the prestage, beside the lane axis on our side, facing the post."""
        nx,ny=post['outward'];x,y,_=post['staging']
        side=1 if -(o.pose[0]-x)*ny+(o.pose[1]-y)*nx>=0 else -1
        best=None
        for sgn in (side,-side):
            hx,hy=x+nx*HOLD_OUT_M-ny*sgn*HOLD_SIDE_M,y+ny*HOLD_OUT_M+nx*sgn*HOLD_SIDE_M
            pose=(hx,hy,post['yaw'])
            if self.clearance([pose])>=PRESTAGE_CLEARANCE_M:return pose
            best=best or pose
        return best

    def yield_needed(self,o,velocity):
        """True when the open-loop move (v, w) would bring us within YIELD_GAP_M of another robot (closing)."""
        robots=[t for t in o.tracks if not (t.known_post or t.grey_block)]
        if not robots:return False
        v,w=velocity;x,y,yaw=o.pose;dt=.1
        def gap(px,py,pyaw,k):
            mine=corners((px,py,pyaw),.4,.3)
            return min(exterior_gap(mine,corners((t.x+t.vx*k*dt,t.y+t.vy*k*dt,t.yaw),t.length,t.width)) for t in robots)
        now=gap(x,y,yaw,0)
        for k in range(1,int(YIELD_HORIZON_S/dt)+1):
            x+=v*math.cos(yaw)*dt;y+=v*math.sin(yaw)*dt;yaw+=w*dt
            g=gap(x,y,yaw,k)
            if g<YIELD_GAP_M and g<=now+1e-3:return True     # closing, or not opening while already close
        return False

    def order_cost(self,start,ids):
        """plan_posts' travel model (s) for a fixed order from start, exit included."""
        travel=0.;previous=start
        for pid in ids:
            travel+=distance(previous,self.posts[pid]['staging'])+.8+.25;previous=self.posts[pid]['staging']
        return (travel+distance(previous,nearest_exit(previous)))/self.speed

    def reorder_cost(self,o):
        """Extra seconds of moving the next post to the end of the order (inf with one post left)."""
        if len(self.order)<2:return math.inf
        return self.order_cost(o.pose[:2],self.order[1:]+self.order[:1])-self.order_cost(o.pose[:2],self.order)

    def expected_wait(self,o,post):
        """Seconds until the busy post is free: a robot in the lane since lane_robot_since finishes its trade in
        other_trade_s; one still approaching needs its distance to the opening / its speed first."""
        ox,oy=post['opening'];best=0.
        for t in o.tracks:
            if t.known_post or t.grey_block:continue
            d=distance(t.xy,(ox,oy));v=math.hypot(t.vx,t.vy)
            if d<distance(post['opening'],post['staging'])+LANE_BUSY_M:   # in the pocket / docking lane
                since=self.lane_robot_since if self.lane_robot_since is not None else o.now
                best=max(best,self.other_trade_s-(o.now-since))
            elif v>.1:
                best=max(best,d/v+self.other_trade_s)
        if best==0. and post['id'] in o.occupied_posts:    # occupied flag without a lane track: assume a docked robot
            since=self.lane_robot_since if self.lane_robot_since is not None else o.now
            best=self.other_trade_s-(o.now-since)
        return max(0.,best)+RESUME_CLEAR_S

    def note_blocker(self,o,pid,post,occupied):
        """Stillness clock of the robot in this post's opening (restarted when it moves > STUCK_MOVE_M)."""
        t=min(o.tracks,key=lambda t:distance((t.x,t.y),post['opening']),default=None) if occupied else None
        if t is not None and distance((t.x,t.y),post['opening'])<.6:
            b=self.blocker
            if b is None or b[0]!=pid or distance((t.x,t.y),b[1])>STUCK_MOVE_M:
                self.blocker=[pid,(t.x,t.y),o.now,o.now]
            else:b[3]=o.now
        elif self.blocker is not None and (self.blocker[0]!=pid or o.now-self.blocker[3]>STUCK_LOST_S):
            self.blocker=None

    def robot_stuck(self,o,pid):
        b=self.blocker
        return b is not None and b[0]==pid and o.now-b[2]>=STUCK_S

    def still_waiting(self,o,post):
        """Inside the occupied wait: the fixed occupied_wait_s, or with wait_estimate also only while the expected
        wait is below the reorder cost."""
        if o.now-self.wait_since>=self.occupied_wait_s:return False
        if not self.wait_estimate:return True
        if self.expected_wait(o,post)<self.reorder_cost(o):return True
        self.wait_gave_up+=1;self.wait_since=o.now-self.occupied_wait_s   # given up: reorder now
        return False

    def lane_occupant(self,o,post):
        """A robot in the post's pocket or docking lane (it will come out past staging), or the occupied flag."""
        if post['id'] in o.occupied_posts:return True
        ox,oy=post['opening'];reach=distance(post['opening'],post['staging'])+LANE_BUSY_M
        return any(distance(t.xy,(ox,oy))<reach for t in o.tracks
                   if not (t.known_post or t.grey_block or math.hypot(t.vx,t.vy)>MAX_ROBOT_MPS
                           or distance(t.xy,o.pose)<SELF_IGNORE_M))

    def wait_off_departure(self,o,post):
        """wait_clear_m: too close to staging while a robot is in the lane: wait at the hold point instead."""
        return (self.wait_clear_m is not None and distance(o.pose,post['staging'])<self.wait_clear_m
                and self.lane_occupant(o,post))

    def we_win_the_race(self,o,post):
        """last_post_race: no robot is in the lane, and we reach staging RACE_MARGIN_S before every robot heading
        for it (each robot: distance to staging / its speed)."""
        sx,sy,_=post['staging'];ox,oy=post['opening']
        ours=distance(o.pose,(sx,sy))/max(self.speed,.1)
        for t in o.tracks:
            if t.known_post or t.grey_block:continue
            if distance(t.xy,(ox,oy))<distance(post['opening'],post['staging'])+LANE_BUSY_M:return False
            v=math.hypot(t.vx,t.vy)
            if v>.1 and distance(t.xy,(sx,sy))/v<ours+RACE_MARGIN_S:return False
        return True

    def keep_trying(self,o):
        """must_complete: True while the clock still leaves the drive to the exit (+ margin)."""
        if not (self.must_complete or self.last_post_race):return False
        until=self.time_limit if self.time_limit is not None else self.must_complete_until_s
        if until is None:return True
        exit_s=distance(o.pose,self.exit_goal(o.pose))/max(self.speed,.1)+MUST_COMPLETE_EXIT_MARGIN_S
        return o.now<until-exit_s

    def perception_timeout(self,o,pid,tag_ready):
        """Decision once the wait for a fresh tag in DOCK / STAGE_STOP passes PERCEPTION_WAIT_S, else None."""
        if tag_ready or self.perception_wait_s is None:
            self.perception_wait_since=None;return None
        if self.perception_wait_since is None:self.perception_wait_since=o.now
        if o.now-self.perception_wait_since<self.perception_wait_s:return None
        self.perception_wait_since=None
        post=self.posts[pid]
        if (self.blind_dock and pid not in self.blind_tried and distance(o.pose,post['staging'])<BLIND_DOCK_STAGE_M
                and abs(wrap(o.pose[2]-post['staging'][2]))<BLIND_DOCK_YAW_RAD):
            self.blind_tried.add(pid);self.blind_start=o.pose;self.blind_t=o.now;self.blind_went=self.blind_back=0.;self.state='BLIND_DOCK'
            return Decision('BLIND_DOCK',velocity=(DOCK_MPS,0.),result='no post fit at staging: blind straight-in dock')
        n=self.perception_timeouts[pid]=self.perception_timeouts.get(pid,0)+1
        self.state='GO_TO_POST';self.prestage_post=None
        if n==1:
            # back out and run in again; without a prestage point (disabled, or no clear one) go to the 2nd step
            if self.prestage_distance_m is not None and self.prestage_pose(self.posts[pid]) is not None:
                self.force_prestage=pid
            return Decision('PERCEPTION_TIMEOUT',velocity=(0.,0.),result='no post fit at staging: back to prestage')
        if n==2 and len(self.order)>1 and not self.no_reorder:
            self.order.append(self.order.pop(0))
            return Decision('REORDER',velocity=(0.,0.),result='no post fit at staging: post moved to the back')
        if self.must_complete and pid not in self.requeued and self.keep_trying(o):
            self.requeued.add(pid);self.perception_timeouts[pid]=0;self.order.append(self.order.pop(0))
            return Decision('REORDER',velocity=(0.,0.),result='no post fit at staging: re-queued once (must_complete)')
        self.order.pop(0);self.missed.add(pid)
        return Decision('PERCEPTION_TIMEOUT',velocity=(0.,0.),result='no post fit at staging: post skipped')

    def tag_inside(self,tag,post):
        """Front wheels inside the pocket by the LiDAR post fit alone (accurate to ~1.5 cm, hand-push 12-11), for when
        the map pose is off near the post: nose -> back wall + nose-to-front-axle < pocket depth, centre within reach."""
        nose_to_axle=TAG_NOSE_M-self.wheelbase/2
        return (tag['back_wall_distance_m']+nose_to_axle<post['pocket_depth_m']-.01
                and abs(tag['lateral_m'])<(post['pocket_width_m']-self.track)/2+.02)

    def wheels_inside(self,pose,post):
        wheels=corners(pose,self.wheelbase,self.track);nx,ny=post['outward'];ox,oy=post['opening']
        count=0
        for x,y in wheels:
            depth=-((x-ox)*nx+(y-oy)*ny);side=-(x-ox)*ny+(y-oy)*nx
            if 0<depth<post['pocket_depth_m'] and abs(side)<post['pocket_width_m']/2:count+=1
        return count>=2

    def tick(self,o):
        d=self._tick(o)
        if d.state=='STAGE_STOP' and self.cycle_start is None:self.cycle_start=o.now
        elif d.state=='DEPART_COMPLETE' and self.cycle_start is not None:
            self.cycles.append(o.now-self.cycle_start);self.cycle_start=None
        if d.velocity and d.state in ('UNDOCK','DEPART_TURN','DEPART_PULL','DEPART_ALIGN','WAIT_POST') and self.yield_needed(o,d.velocity):
            return Decision('YIELD',velocity=(0.,0.),result='yield to robot ('+d.state+')')
        d=self.rear_guard(o,d)
        d=self.cross_guard(o,d)
        floor=self.min_request_mps
        if floor>0 and d.velocity and 1e-3<abs(d.velocity[0])<floor:
            v,w=d.velocity;scale=floor/abs(v)
            d=replace(d,velocity=(v*scale,w*scale))
        if floor>0 and d.speed_limit and d.speed_limit<floor:   # routed legs too: the follower caps at the limit
            d=replace(d,speed_limit=floor)
        return d

    def cross_conflict(self,o,speed):
        """A moving robot whose predicted footprint closes to within CROSS_GAP_M of ours inside CROSS_HORIZON_S."""
        x0,y0,yaw0=o.pose;held=self.cross_since is not None and not self.cross_timed_out
        v=speed if held else max(o.linear_speed_mps,0.)
        w=0. if held else o.angular_speed_rps
        if v<.05:return None
        dt=.1;mine=[(x0,y0,yaw0)]
        for _ in range(int(round(CROSS_HORIZON_S/dt))):
            x,y,yaw=mine[-1];mine.append((x+v*math.cos(yaw)*dt,y+v*math.sin(yaw)*dt,yaw+w*dt))
        mine=[corners(p,.4,.3) for p in mine]
        for t in o.tracks:
            if t.known_post or t.grey_block or t.moving_for<CROSS_MOVING_S:continue
            u=math.hypot(t.vx,t.vy);h=math.atan2(t.vy,t.vx)
            if u<CROSS_MIN_MPS or distance(t.xy,(x0,y0))>CROSS_HORIZON_S*(v+u)+1.:continue
            past=self.cross_heading.get(t.id) or [(o.now,h)]
            if not CROSS_MEAN_RAD<=abs(wrap(sum(a for _,a in past)/len(past)-yaw0))<=math.pi-CROSS_MEAN_RAD:continue
            turn=turn_rate(past);tx,ty=t.xy;now=None
            for k,m in enumerate(mine):
                if k:tx+=u*math.cos(h)*dt;ty+=u*math.sin(h)*dt;h+=turn*dt
                # crossing: judged at its heading now or on the way (a curving robot turns into our side)
                g=exterior_gap(m,corners((tx,ty,h),t.length,t.width))
                if now is None:now=g
                elif g<CROSS_GAP_M and g<now-1e-3 and CROSS_ANGLE_RAD<=abs(wrap(h-yaw0))<=math.pi-CROSS_ANGLE_RAD:return t
        return None

    def note_headings(self,o):
        """Velocity direction of each moving track over the last CROSS_TURN_FIT_S (for its turn rate)."""
        new={}
        for t in o.tracks:
            if math.hypot(t.vx,t.vy)<CROSS_MIN_MPS:continue
            old=[e for e in self.cross_heading.get(t.id,[]) if o.now-e[0]<=CROSS_TURN_FIT_S]
            h=math.atan2(t.vy,t.vx)
            new[t.id]=old+[(o.now,old[-1][1]+wrap(h-old[-1][1]) if old else h)]
        self.cross_heading=new

    def cross_guard(self,o,d):
        """cross_yield: brake on a routed leg for a robot predicted to cross into us, at most CROSS_HOLD_S per hold."""
        if not self.cross_yield:return d
        self.note_headings(o)
        if not d.goal:                         # open-loop moves have yield_needed; a stop needs no guard
            self.cross_since=self.cross_clear_since=None;self.cross_timed_out=False
            return d
        robot=self.cross_conflict(o,min(d.speed_limit or self.speed,self.speed))
        if robot is not None:
            self.cross_clear_since=None
            if self.cross_since is None:self.cross_since=o.now;self.cross_holds+=1
        elif self.cross_since is None:return d
        else:
            if self.cross_clear_since is None:self.cross_clear_since=o.now
            if o.now-self.cross_clear_since>=CROSS_CLEAR_S:
                self.cross_since=self.cross_clear_since=None;self.cross_timed_out=False
                return d
        if self.cross_timed_out:return d
        if o.now-self.cross_since>=CROSS_HOLD_S:
            self.cross_timed_out=True;self.cross_timeouts+=1
            return d
        return Decision('CROSS_YIELD',velocity=(0.,0.),geofence=d.geofence,result='robot crossing, holding ('+d.state+')')

    def rear_guard(self,o,d):
        """Hold a reverse while the rear camera sees a robot within REAR_HOLD_M; never reverse toward it."""
        if not self.rear_hold_s:return d
        if not d.velocity or d.velocity[0]>-1e-3:
            self.rear_hold_since=None;self.rear_timed_out=False;self.rear_clear_since=None   # a forward move or a stop ends this reverse
            return d
        gap=getattr(o,'rear_robot_m',None)
        if gap is None or not gap<REAR_HOLD_M:
            if self.rear_hold_since is None:return d
            if self.rear_clear_since is None:self.rear_clear_since=o.now
            if o.now-self.rear_clear_since>=REAR_CLEAR_S:return d
            return Decision('REAR_HOLD',velocity=(0.,0.),result=f'rear clear for {o.now-self.rear_clear_since:.1f} s ({d.state})')
        self.rear_clear_since=None
        if self.rear_hold_since is None:self.rear_hold_since=o.now;self.rear_holds+=1
        held=o.now-self.rear_hold_since
        if held<self.rear_hold_s:
            return Decision('REAR_HOLD',velocity=(0.,0.),result=f'robot {gap:.2f} m behind ({d.state})')
        if not self.rear_timed_out:self.rear_timed_out=True;self.rear_hold_timeouts+=1   # diagnostics: held longer than rear_hold_s
        return Decision('REAR_HOLD',velocity=(0.,0.),result=f'robot {gap:.2f} m behind ({d.state}): no reverse toward it')

    def _tick(self,o):
        if self.time_limit is not None and o.now>=self.time_limit:
            return Decision('DONE',velocity=(0.,0.),result='heat_timeout')
        if self.state!='EXIT' and not inside(o.pose,0):
            return Decision('DONE',velocity=(0.,0.),result='premature_exit')
        if (self.exit_by_s is not None and self.order and self.state in ('GO_TO_POST','STAGE_STOP')
                and distance(o.pose,self.posts[self.order[0]]['opening'])>EXIT_BY_COMMIT_M and self.too_late(o)):
            self.late_skips=len(self.order);self.skipped|=set(self.order);self.order=[]
        # Near beep (TRADER_NEAR_BEEP_M, Johnny 12-11 14:40): within this of any unvisited post's opening, stop, beep 0.5 s,
        # count it visited and go on to the next post (no dock). Outside UNDOCK/DEPART so a real dock's exit is untouched.
        if self.state=='NEAR_BEEP':
            if o.now<self.trade_until:return Decision('BEEP',velocity=(0.,0.))
            self.state='GO_TO_POST'
        elif self.near_beep_m and self.state in ('GO_TO_POST','STAGE_STOP','DOCK','BLIND_DOCK','BLIND_ABORT','REALIGN','WAIT_POST'):
            for q in list(self.order):
                if distance(o.pose,self.posts[q]['opening'])<=self.near_beep_m:
                    self.order.remove(q);self.visited.add(q);self.state='NEAR_BEEP';self.trade_until=o.now+.5
                    return Decision('BEEP',velocity=(0.,0.),beep_s=.5,result=f'near beep {q}')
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
        if self.state in ('BLIND_DOCK','BLIND_ABORT'):
            # Travel from wheel speed, never the map (11:13 run: a post-fit correction swung the map heading 36 deg in
            # 0.2 s mid-dock; the old map heading hold then steered the car into the post arm at 0.65 m/s).
            dt=min(max(o.now-self.blind_t,0.),.5);self.blind_t=o.now
            if self.state=='BLIND_DOCK':self.blind_went+=max(o.linear_speed_mps,0.)*dt
            else:self.blind_back+=max(-o.linear_speed_mps,0.)*dt
        if self.state=='BLIND_DOCK':
            went=self.blind_went
            held=o.blocked_for>=BLIND_DOCK_HOLD_S
            if held and went>=BLIND_DOCK_MIN_M:
                self.trade_until=o.now+.5;self.state='BLIND_BEEP'
                return Decision('BEEP',velocity=(0.,0.),beep_s=.5,result='blind dock: held at the back wall')
            if held or went>=BLIND_DOCK_MAX_M:
                # not the back wall: back out the way it came in, then the usual no-fit steps for this post
                self.perception_timeouts[pid]=self.perception_timeouts.get(pid,0)+1
                self.blind_back=0.;self.state='BLIND_ABORT'
                return Decision('BLIND_ABORT',velocity=(0.,0.),result=f'blind dock: no back wall ({went:.2f} m)')
            # Dead straight (Johnny 12-11 11:15): no steering command at all, so nothing from the map can turn it.
            return Decision('BLIND_DOCK',velocity=(DOCK_MPS,0.))
        if self.state=='BLIND_BEEP':
            if o.now<self.trade_until:return Decision('BEEP',velocity=(0.,0.))
            self.visited.add(pid);self.undock_start=o.pose;self.state='UNDOCK'
        if self.state=='BLIND_ABORT':
            if self.blind_back<self.blind_went-.05:
                return Decision('BLIND_ABORT',velocity=(-.08,0.))
            self.state='GO_TO_POST'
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
            if self.wait_post!=pid:
                self.wait_post,self.wait_since,self.lane_free_since=pid,None,None;self.aside_target=None;self.aside_done=False
                self.lane_robot_since=None
            if self.blocked_close:self.note_blocker(o,pid,post,occupied)
            busy=self.occupied_wait_s and self.lane_busy(o,post,occupied,incoming_only=at_stage<.6)
            # Debounce (J45 04:25 12-11): grass blobs made the lane 'busy' for 0.1-1.2 s at a time and every flicker
            # turned the car off its run-in. A robot (not the occupied flag) must keep the lane busy BUSY_CONFIRM_S
            # before we start waiting; once waiting, the existing RESUME_CLEAR_S rule decides.
            if busy and not occupied and self.wait_since is None:
                if self.busy_since is None:self.busy_since=o.now
                busy=o.now-self.busy_since>=BUSY_CONFIRM_S
            elif not busy:self.busy_since=None
            if busy and self.last_post_race and len(self.order)==1 and not occupied and self.we_win_the_race(o,post):
                busy=False;self.races+=1      # go now: we dock before the incoming robot gets there
            if busy:self.lane_free_since=None
            elif self.wait_since is not None and self.lane_free_since is None:self.lane_free_since=o.now
            if busy and self.lane_robot_since is None:self.lane_robot_since=o.now
            elif not busy and not occupied:self.lane_robot_since=None
            settling=(not busy and self.wait_since is not None and not occupied
                      and o.now-self.lane_free_since<RESUME_CLEAR_S)
            if busy or settling:
                if self.wait_since is None:self.wait_since=o.now
                if self.still_waiting(o,post):
                    self.state='GO_TO_POST';self.prestage_post=None
                    if self.wait_off_departure(o,post):
                        return Decision('WAIT_POST',goal=self.hold_pose(o,post),goal_checker='staging_goal_checker',speed_limit=min(self.speed,FINAL_APPROACH_SPEED_MPS),
                                        result='post occupied, waiting off its departure path')
                    if at_stage<ASIDE_NEAR_M:
                        move=None if self.aside_done or self.wait_here(o,post) else self.step_aside(o,post)
                        if move:return Decision('WAIT_POST',velocity=move,result='post occupied, stepping off the run-in')
                        return Decision('WAIT_POST',velocity=(0.,0.),result='post occupied, waiting here')
                    if self.wait_here(o,post):
                        return Decision('WAIT_POST',velocity=(0.,0.),result='post occupied, waiting here')
                    return Decision('WAIT_POST',goal=self.hold_pose(o,post),goal_checker='staging_goal_checker',speed_limit=min(self.speed,FINAL_APPROACH_SPEED_MPS),
                                    result='post occupied, waiting beside the lane')
            elif not occupied:self.wait_since=None;self.lane_free_since=None;self.aside_target=None;self.aside_done=False;self.close_since=None
            early=bool(self.blocked_close and self.departure_policy and occupied and len(self.order)>1
                       and (self.close_since is not None or self.robot_stuck(o,pid)))
            if early and self.wait_post==pid and self.early_post!=pid:self.early_post=pid;self.early_attempts+=1
            if (occupied or o.blocked_for>5) and len(self.order)>1 and not early and not self.no_reorder:
                self.state='GO_TO_POST';self.order.append(self.order.pop(0));return Decision('REORDER',velocity=(0.,0.))
            if occupied and self.keep_trying(o):
                # must_complete, last post: never ATTEMPTED + exit; start another wait beside the lane.
                self.wait_since=o.now;self.lane_free_since=None;self.aside_done=False;self.must_complete_waits+=1
                return Decision('WAIT_POST',velocity=(0.,0.),result='post occupied, must complete: waiting again')
            if occupied:
                # Keep a 0.3 m gap to the observed robot (adapter supplies tracks).
                near=min((exterior_gap(corners(o.pose,.4,.3),corners((*t.xy,t.yaw),t.length,t.width)) for t in o.tracks),default=math.inf)
                creeping=self.close_since is not None
                if near<=ATTEMPT_GAP_M or (creeping and (o.blocked_for>0 or o.now-self.close_since>=BLOCKED_CLOSE_S)):
                    self.attempted.add(pid);self.close_since=None
                    if self.blocked_close and self.departure_policy:
                        # leave as after a trade (DEPART_CLEAR_STOP pops the post), after holding still for the beep
                        self.state='UNDOCK';self.undock_start=o.pose;self.trade_until=o.now+.5
                    else:self.order.pop(0)
                    return Decision('ATTEMPTED',velocity=(0.,0.),beep_s=.5,result='blocked_attempt_not_trade')
                if self.blocked_close and (creeping or at_stage<BLOCKED_CLOSE_STAGE_M):
                    if not creeping:self.close_since=o.now
                    return Decision('GO_TO_POST',velocity=(self.blocked_close,0.),result='blocked post: closing to the robot')
            if not occupied and capture and abs(o.linear_speed_mps)<=.23 and abs(o.angular_speed_rps)<=.4:
                if self.state!='STAGE_STOP' or not stopped:
                    self.state='STAGE_STOP'
                    return Decision('STAGE_STOP',velocity=(0.,0.))
                self.state='DOCK'
            elif self.state=='STAGE_STOP' and not tag_ready and not occupied:
                return self.perception_timeout(o,pid,tag_ready) or Decision('STAGE_STOP',velocity=(0.,0.))
            elif not occupied and self.force_prestage!=pid and at_stage<DOCK_START_M and abs(wrap(o.pose[2]-post['yaw']))<DOCK_START_YAW_RAD and stopped:
                self.state='DOCK'
            else:
                self.state='GO_TO_POST';self.perception_wait_since=None
                return self.approach(o,pid,post,at_stage,occupied)
        if self.state=='DOCK':
            if not tag_ready:
                return self.perception_timeout(o,pid,tag_ready) or Decision('DOCK_WAIT_PERCEPTION',velocity=(0.,0.))
            self.perception_wait_since=None
            # Inside the pocket a beep always beats none: no lower bound (BEEP_MIN_M only documents the calibration).
            if (self.wheels_inside(o.pose,post) or self.tag_inside(tag,post)) and tag['back_wall_distance_m']<=BEEP_MAX_M:
                self.trade_until=o.now+.5;self.state='BEEP'
                return Decision('BEEP',velocity=(0.,0.),beep_s=.5)
            outer=tag['back_wall_distance_m']>.35
            # Inside 0.35 m never REALIGN (J45 04:18 12-11: it left DOCK at the pocket entrance and the forward-only goal
            # behind it jammed the car on the arm); +-10 deg in the pocket still counts as docked (Johnny). Keep creeping.
            if outer and (abs(tag['lateral_m'])>.17 or abs(tag['yaw_error_rad'])>.60):
                # Re-stage via Nav2 instead of trying an impossible stationary turn.
                self.state='GO_TO_POST';return Decision('REALIGN',goal=tuple(post['staging']),goal_checker='staging_goal_checker')
            if tag['back_wall_distance_m']<=.03:return Decision('DOCK_TOO_CLOSE',velocity=(0.,0.))
            # Initial curvature of a cubic that meets the centreline tangentially.
            # The lookahead floor keeps steering finite near the back wall.
            lookahead=max(.16,tag['back_wall_distance_m']-.30)
            curvature=6*tag['lateral_m']/lookahead**2+4*math.sin(tag['yaw_error_rad'])/lookahead
            return Decision('DOCK',velocity=(DOCK_MPS,max(-DOCK_MAX_WZ,min(DOCK_MAX_WZ,DOCK_MPS*curvature))))
        if self.state=='BEEP':
            if not self.wheels_inside(o.pose,post):
                self.state='DOCK';return Decision('TRADE_INVALID',velocity=(0.,0.))
            if o.now<self.trade_until:return Decision('BEEP',velocity=(0.,0.))
            # Count only while wheels remain physically inside throughout the beep.
            if not self.wheels_inside(o.pose,post):
                self.state='DOCK';return Decision('TRADE_INVALID',velocity=(0.,0.))
            self.visited.add(pid);self.undock_start=o.pose;self.state='UNDOCK'
        if self.state=='UNDOCK' and pid in self.attempted and o.now<self.trade_until:
            return Decision('ATTEMPTED',velocity=(0.,0.),result='blocked attempt: beep')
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
            if abs(error)>math.pi/2:
                # Destination behind (after a reorder, e.g. to the opposite post): never wait here forever. Pull
                # straight until clear of the post, then Nav2 routes from there.
                if distance(o.pose,post['opening'])>=p['handoff_clearance_m']:
                    self.state='DEPART_CLEAR_STOP';self.stop_since=None
                    return Decision('DEPART_CLEAR_STOP',velocity=(0.,0.),result='pullout destination is behind')
                return Decision('DEPART_ALIGN',velocity=(p['tangent_speed_mps'],0.),result='pullout destination is behind')
            if abs(error)<=p['handoff_heading_tolerance_rad']:
                if distance(o.pose,post['opening'])<p['handoff_clearance_m']:
                    return Decision('DEPART_WAIT_CLEARANCE',velocity=(0.,0.),result='post clearance not reached')
                self.state='DEPART_CLEAR_STOP';self.stop_since=None
                return Decision('DEPART_CLEAR_STOP',velocity=(0.,0.))
            return Decision('DEPART_ALIGN',velocity=(p['turn_speed_mps'],math.copysign(p['turn_speed_mps']/p['turn_radius_m'],error)))
