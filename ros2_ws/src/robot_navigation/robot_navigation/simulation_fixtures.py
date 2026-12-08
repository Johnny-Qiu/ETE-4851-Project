"""Explicit geometry fixtures for game integration, never real perception.

Robot dimensions, sensor offsets/FOV and scenario trajectories are arguments.
These helpers allow an independent simulated referee and labelled oracle tags
while the real camera tag pipeline is unavailable.
"""
import math
from .events import Track,corners,exterior_gap,wrap,nearest_exit


def route_state(points,distance):
    if not points or not math.isfinite(distance) or distance<0:raise ValueError('Invalid route/distance')
    remaining=distance
    for a,b in zip(points,points[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy)
        if length and remaining<length:
            f=remaining/length
            return (a[0]+f*dx,a[1]+f*dy),(dx/length,dy/length),False
        remaining-=length
    return tuple(points[-1][:2]),(0.,0.),True


def oracle_track(now,configuration):
    """Scenario kinematic opponent; seen is referee-relative seconds."""
    if now<configuration['spawn_at_s']:return None
    speed=configuration['speed_mps'];moving=max(0.,now-configuration['move_at_s'])
    if not math.isfinite(speed) or speed<=0:raise ValueError('Scenario speed must be positive')
    deploy=configuration.get('deploy_points')
    if deploy and now<configuration['move_at_s']:
        # Optional scripted deployment drive (ends at points[0]); opponent.lua matches.
        dspeed=configuration.get('deploy_speed_mps',speed);dmoving=max(0.,now-configuration['deploy_at_s'])
        position,direction,finished=route_state(deploy,dmoving*dspeed)
        if not finished:
            vx,vy=(0.,0.) if dmoving==0 else (dspeed*direction[0],dspeed*direction[1])
            yaw=math.atan2(vy,vx) if vx or vy else configuration['parked_yaw']
            return Track(configuration['id'],*position,vx=vx,vy=vy,seen=now,yaw=yaw,
                         length=configuration['length_m'],width=configuration['width_m'],moving_for=dmoving)
    position,direction,finished=route_state(configuration['points'],moving*speed)
    vx,vy=(0.,0.) if moving==0 or finished else (speed*direction[0],speed*direction[1])
    yaw=math.atan2(vy,vx) if vx or vy else configuration['parked_yaw']
    return Track(configuration['id'],*position,vx=vx,vy=vy,seen=now,yaw=yaw,
                 length=configuration['length_m'],width=configuration['width_m'],
                 moving_for=moving if vx or vy else 0.)


def keyframe_track(now,configuration):
    """Scripted Event 4 opponent (scenario 'traders'): piecewise-linear [t, x, y, yaw] keyframes in referee seconds.
    Present from the first keyframe to the last (it has left the field by then). Not a model of a real car: it
    follows its timetable and never reacts to us. trader_opponent.lua moves the CoppeliaSim body the same way."""
    frames=configuration['keyframes']
    if now<frames[0][0] or now>frames[-1][0]:return None
    for a,b in zip(frames,frames[1:]):
        if now<=b[0]:break
    dt=b[0]-a[0];f=(now-a[0])/dt if dt>0 else 1.
    x=a[1]+f*(b[1]-a[1]);y=a[2]+f*(b[2]-a[2]);yaw=a[3]+f*wrap(b[3]-a[3])
    vx,vy=((b[1]-a[1])/dt,(b[2]-a[2])/dt) if dt>0 else (0.,0.)
    return Track(configuration['id'],x,y,vx=vx,vy=vy,seen=now,yaw=wrap(yaw),
                 length=configuration['length_m'],width=configuration['width_m'],moving_for=1. if vx or vy else 0.)


def oracle_tags(pose,now,posts,*,nose_offset,lidar_x,hfov_rad,max_range_m,front_range):
    """Perfect tag pose fixture gated by field of view AND a real front scan.

    Distance is along the nose axis to the inside back wall. The fixture does
    not claim tag IDs, image detection, camera extrinsic calibration or noise.
    """
    x,y,yaw=pose;hx,hy=math.cos(yaw),math.sin(yaw);tags={}
    for post in posts:
        nx,ny=post['outward'];ox,oy=post['opening']
        bx,by=ox-nx*post['pocket_depth_m'],oy-ny*post['pocket_depth_m']
        forward=(bx-x)*hx+(by-y)*hy;lateral_to_tag=-(bx-x)*hy+(by-y)*hx
        facing=-(hx*nx+hy*ny)
        if facing<=0 or forward<=0 or forward>max_range_m or abs(math.atan2(lateral_to_tag,forward))>hfov_rad/2:continue
        side=-(x-ox)*ny+(y-oy)*nx
        if abs(side)>post['pocket_width_m']/2:continue  # arms occlude the pocket tag
        center_distance=(x-bx)*nx+(y-by)*ny
        expected_range=center_distance/facing-lidar_x
        agrees=front_range is not None and math.isfinite(front_range) and abs(front_range-expected_range)<.08
        tags[post['id']]=dict(seen=now,back_wall_distance_m=center_distance/facing-nose_offset,
                              lateral_m=side,yaw_error_rad=wrap(post['yaw']-yaw),lidar_clear=agrees)
    return tags


def post_rectangles(post):
    """2D union of back wall and two arms, derived from the STL post contract."""
    nx,ny=post['outward'];ox,oy=post['opening'];depth=post['pocket_depth_m'];width=post['pocket_width_m']
    back=post['depth_m']-depth;arm=(post['width_m']-width)/2
    if min(back,arm,depth,width)<=0:raise ValueError('Invalid U-post dimensions')
    result=[corners((ox-nx*(depth+back/2),oy-ny*(depth+back/2),post['yaw']),back,post['width_m'])]
    for sign in (-1,1):
        side=sign*(width/2+arm/2)
        result.append(corners((ox-nx*depth/2-ny*side,oy-ny*depth/2+nx*side,post['yaw']),depth,arm))
    return result


def segment_hits_polygon(a,b,polygon):
    # Convex clipping with no assumptions about clockwise winding.
    lo,hi=0.,1.;area=sum(p[0]*q[1]-q[0]*p[1] for p,q in zip(polygon,polygon[1:]+polygon[:1]));sign=1 if area>0 else -1
    dx,dy=b[0]-a[0],b[1]-a[1]
    for p,q in zip(polygon,polygon[1:]+polygon[:1]):
        ex,ey=q[0]-p[0],q[1]-p[1]
        start=sign*(ex*(a[1]-p[1])-ey*(a[0]-p[0]));change=sign*(ex*dy-ey*dx)
        if abs(change)<1e-12:
            if start<0:return False
        elif change>0:lo=max(lo,-start/change)
        else:hi=min(hi,-start/change)
        if lo>hi:return False
    return hi>=0 and lo<=1


def oracle_detectable(own_pose,target_xy,detection_range_m,occluders=()):
    """Oracle sensing gate for search tests: None means always detected.

    Only the given occluders block the line (covers; posts too when the
    scenario says so: our 7.4 in LiDAR plane is below the 8 in post walls).
    A test fixture, not a model of the LiDAR or camera.
    """
    if detection_range_m is None:return True
    if math.dist(own_pose[:2],target_xy)>detection_range_m:return False
    return not any(segment_hits_polygon(own_pose,target_xy,p) for p in occluders)


def shot_geometry(own_pose,other_pose,own_size,other_size,posts,occluders=()):
    gap=exterior_gap(corners(own_pose,*own_size),corners(other_pose,*other_size))
    polygons=[p for post in posts for p in post_rectangles(post)]+list(occluders)
    clear=not any(segment_hits_polygon(own_pose,other_pose,p) for p in polygons)
    return dict(gap_m=gap,line_of_sight=clear,within_rule_range=gap<=.4572)


def docking_restarts(states):
    """Count a return to staging even when status sampling misses REALIGN."""
    docking=False
    restarts=0
    for state in states:
        if state in ('DOCK','DOCK_WAIT_PERCEPTION','DOCK_TOO_CLOSE','TRADE_INVALID'):
            docking=True
        elif state=='REALIGN' or (docking and state in ('GO_TO_POST','STAGE_STOP')):
            restarts+=1
            docking=False
        elif state=='UNDOCK' or state.startswith('DEPART_'):
            docking=False
    return restarts


def undock_travel(samples,beeps,referee_start_s,limit_m=.25,minimum_turn_rad=0.,departure_geometry=None):
    """Measure actual reverse path after each accepted trade, including coast.

    Uses stamped truth poses, not commands or the strategy's projected cutoff.
    With a controlled turn, require its measured stopped completion before the
    final 5 cm continuous forward/Nav2 handoff. Also report all reverse travel
    until the next accepted trade/end, so late route reversal cannot disappear.
    """
    if referee_start_s is None or not math.isfinite(referee_start_s):raise ValueError('Missing referee time for undock validation')
    if type(limit_m) not in (int,float) or not math.isfinite(limit_m) or limit_m<=0:raise ValueError('Invalid strategy reverse bound')
    if type(minimum_turn_rad) not in (int,float) or not math.isfinite(minimum_turn_rad) or minimum_turn_rad<0:raise ValueError('Invalid turn requirement')
    result=[];accepted=[b for b in beeps if b.get('role')=='trader' and b.get('valid') and b.get('completed')]
    for index,beep in enumerate(accepted):
        begin=referee_start_s+beep['elapsed_s'];end=referee_start_s+accepted[index+1]['elapsed_s'] if index+1<len(accepted) else math.inf
        reverse=0.;total_reverse=0.;forward=0.;backed=False;complete=False;turn_ready=minimum_turn_rad<=0.
        turn_initial_yaw=None;forward_began=False;observed_turn=None;clear_ready=departure_geometry is None
        verified_at=None;target=None;route_max_distance=None
        posts={p['id']:p for p in departure_geometry['posts']} if departure_geometry else {}
        if departure_geometry and index+1<len(accepted):target=posts[accepted[index+1]['post']]['staging'][:2]
        for a,b in zip(samples,samples[1:]):
            if b['t']<=begin or b['t']<=a['t']:continue
            if a['t']>=end:break
            fraction=max(0.,(min(b['t'],end)-max(a['t'],begin))/(b['t']-a['t']))
            dx=b['x']-a['x'];dy=b['y']-a['y'];travel=math.hypot(dx,dy)*fraction
            heading=a['yaw']+wrap(b['yaw']-a['yaw'])/2
            longitudinal=(dx*math.cos(heading)+dy*math.sin(heading))*fraction
            if longitudinal < -1e-5:total_reverse+=travel
            if complete:
                if longitudinal < -1e-5 and b.get('v',0.)<-.03 and target is not None:
                    gap=math.hypot(b['x']-target[0],b['y']-target[1]);route_max_distance=max(route_max_distance or 0.,gap)
                continue
            if longitudinal < -1e-5:
                reverse+=travel;backed=True;forward=0.
            if not turn_ready:
                stopped=abs(b.get('v',math.inf))<.03 and abs(b.get('w',math.inf))<.05
                if backed and stopped and not forward_began:
                    turn_initial_yaw=b['yaw']
                    if departure_geometry and index+1==len(accepted):target=nearest_exit((b['x'],b['y'],b['yaw']))[:2]
                if backed and longitudinal>1e-5:forward_began=True
                if turn_initial_yaw is not None and forward_began and abs(wrap(b['yaw']-turn_initial_yaw))>=minimum_turn_rad and stopped:
                    observed_turn=abs(wrap(b['yaw']-turn_initial_yaw))
                    turn_ready=True;forward=0.
                continue
            if not clear_ready:
                stopped=abs(b.get('v',math.inf))<.03 and abs(b.get('w',math.inf))<.05
                opening=posts[beep['post']]['opening']
                gap=math.hypot(b['x']-opening[0],b['y']-opening[1])
                heading_error=abs(wrap(math.atan2(target[1]-b['y'],target[0]-b['x'])-b['yaw'])) if target is not None else math.inf
                if stopped and gap>=departure_geometry['handoff_clearance_m'] and heading_error<=departure_geometry['handoff_audit_heading_rad']:
                    clear_ready=True;forward=0.
                continue
            if longitudinal>1e-5 and backed:
                forward+=travel
                if forward>=.05:complete=True;verified_at=b['t']
        result.append(dict(post=beep['post'],reverse_distance_m=reverse,forward_departure_verified=complete,
                           stopped_turn_verified=turn_ready,minimum_turn_rad=minimum_turn_rad,
                           observed_stopped_turn_rad=observed_turn,
                           clearance_stop_verified=clear_ready,departure_verified_at_s=verified_at,route_target_xy=target,
                           additional_route_reverse_max_target_distance_m=route_max_distance,
                           total_reverse_until_next_trade_or_end_m=total_reverse,additional_route_reverse_m=max(0.,total_reverse-reverse),
                           limit_m=limit_m,passed=complete and reverse<=limit_m))
    return result
