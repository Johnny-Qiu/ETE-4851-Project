import json
import math


def world_to_body(q,vector):
    """Rigid rotation of a world vector into the tilted base_link frame."""
    x,y,z,w=q;vx,vy,vz=vector
    return ((1-2*(y*y+z*z))*vx+2*(x*y+z*w)*vy+2*(x*z-y*w)*vz,
            2*(x*y-z*w)*vx+(1-2*(x*x+z*z))*vy+2*(y*z+x*w)*vz,
            2*(x*z+y*w)*vx+2*(y*z-x*w)*vy+(1-2*(x*x+y*y))*vz)


def relative_imu_quaternion(q, initial_yaw):
    """Remove initial world yaw, retaining the raw sensor mount rotation."""
    x,y,z,w=q
    s,c=math.sin(-initial_yaw/2),math.cos(-initial_yaw/2)
    return (c*x-s*y,c*y+s*x,c*z+s*w,c*w-s*z)


def image_bgr(raw,width,height):
    """CoppeliaSim bottom-up RGB -> interface upright packed bgr8."""
    if len(raw)!=width*height*3:raise ValueError('Unexpected image byte count')
    result=bytearray(len(raw))
    for y in range(height):
        source=raw[(height-1-y)*width*3:(height-y)*width*3]
        row=bytearray(source);row[0::3]=source[2::3];row[2::3]=source[0::3]
        result[y*width*3:(y+1)*width*3]=row
    return bytes(result)


def finite_command(vx,vy,wz):
    return all(math.isfinite(v) for v in (vx,vy,wz))


def ranges_front_only(values,angle_min,increment,yaw,upside_down):
    """Unknown rear sector = NaN, not inf (which would falsely ray-clear it)."""
    out=[]
    for i,d in enumerate(values):
        bearing=yaw+(-1 if upside_down else 1)*(angle_min+i*increment)
        out.append(float('nan') if math.cos(bearing)<-1e-8 else float('inf') if d>=12 else float(d))
    return out


def reflex_mount(mount):
    """robot_description load_mount() dict -> the mount robot_hardware.safety.SafetyReflex expects (base_node's
    load_mount: laser frame, x/y in base_link, roll pi when upside down, resolved yaw)."""
    return dict(frame=mount.get('frame','laser'),x=float(mount['x_m']),y=float(mount['y_m']),
                roll=math.pi if mount.get('upside_down') else 0.,yaw=float(mount['resolved_yaw_rad']))


def drive_model_command(model,vx,vy,wz):
    """base_node.drive() speed path (2026-12-09, E4N realistic clock): the car turns /cmd_vel speed into a throttle with
    DriveModel.throttle_for (|v| < min_speed -> 0, else at least min_moving_throttle, 15 % = ~0.22 m/s on grass) and
    moves at speed_for(throttle). The CoppeliaSim base honours any speed, so without this the 0.08 m/s dock/undock
    creeps run literally and E4N times are not the car's. vy and wz are scaled with vx (same path curvature).
    model=None or vx=0 -> unchanged. No throttle ramp (0.3 s 0->100 %); the plant has its own acceleration."""
    if model is None or vx==0:
        return vx,vy,wz
    v=model.speed_for(model.throttle_for(vx))
    k=v/vx
    return v,vy*k,wz*k


def reflex_limit(reflex,t,vx):
    """base_node.drive(): clip vx to the LiDAR reflex limit. Returns (vx, safety_stop): safety_stop = a forward
    request cut below 0.02 m/s (base_node: below the drive model's min speed; the sim plant has none)."""
    if reflex is None or vx==0:
        return vx,False
    limit=reflex.speed_limit(t,vx)
    if abs(vx)<=limit:
        return vx,False
    return math.copysign(limit,vx),vx>0 and limit<.02


def reflex_status(reason,wheel_vx,limited_to,safety_stop,clear_distance):
    """The sim base's drive/status as base_node's JSON (the sim plant only gives a reason string): goal_follower reads
    reason ('Safety...' = blocked), safety_stop and clear_ahead; game_core reads safety_stop."""
    return json.dumps(dict(state='ARMED',reason=f'Safety limit {limited_to:.2f} m/s' if limited_to is not None else str(reason),
                           v=round(float(wheel_vx),3),safety_stop=bool(safety_stop),
                           clear_ahead=round(clear_distance,2) if math.isfinite(clear_distance) else None))


def command_is_fresh(received_wall, stamp, sim_time, wall_time, timeout=.5):
    """Both original ROS stamp and arrival lease must remain fresh."""
    if not all(math.isfinite(v) for v in (received_wall,stamp,sim_time,wall_time)):
        return False
    return 0 <= wall_time-received_wall <= timeout and 0 <= sim_time-stamp <= timeout


def referee_state(observation,sim_time,wall_time):
    """Simulation opponent authority expires independently of a stalled /clock."""
    inactive=dict(active=False)
    if observation is None:return inactive
    received,payload=observation
    if not isinstance(payload,dict) or payload.get('active') is not True:return inactive
    start=payload.get('start_s')
    if type(start) not in (int,float) or not math.isfinite(start) or start<0:return inactive
    if not all(math.isfinite(v) for v in (received,sim_time,wall_time)):return inactive
    if not 0<=wall_time-received<=.3 or start>sim_time+.05:return inactive
    result=dict(active=True,start_s=float(start))
    stop=payload.get('stop_s')
    if stop is not None:
        if type(stop) not in (int,float) or not math.isfinite(stop) or not start<=stop<=sim_time+.05:return inactive
        result['stop_s']=float(stop)
    move=payload.get('opponent_move_at_s')
    # Optional: referee-decided move time of a reactive scripted opponent.
    if type(move) in (int,float) and math.isfinite(move) and move>=0:result['opponent_move_at_s']=float(move)
    return result
