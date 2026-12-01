"""Convert the tracker contract into referee-relative, map-frame observations."""
import math
from dataclasses import asdict
from .events import Track,wrap


def tracker_tracks(payload,referee_start,map_from_frame=(0.,0.,0.)):
    tx,ty,yaw=map_from_frame;c,s=math.cos(yaw),math.sin(yaw)
    result=[]
    for item in payload.get('tracks',[]):
        track=Track(**item)
        if not all(math.isfinite(v) for v in (track.x,track.y,track.vx,track.vy,track.seen,track.yaw,track.length,track.width)):
            raise ValueError('Non-finite perception track')
        if track.length<=0 or track.width<=0:raise ValueError('Track extent must be positive')
        x,y=track.x,track.y;vx,vy=track.vx,track.vy
        track.x=tx+c*x-s*y;track.y=ty+s*x+c*y
        track.vx=c*vx-s*vy;track.vy=s*vx+c*vy
        track.yaw=wrap(track.yaw+yaw);track.seen-=referee_start
        result.append(asdict(track))
    return result
