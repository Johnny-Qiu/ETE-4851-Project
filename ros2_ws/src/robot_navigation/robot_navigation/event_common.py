"""Shared Events 3/4 types and geometry. SI units, field map frame, explicit referee time.

Perception enters as observations; the strategy classes never fabricate tracks/tags or
grant a valid hit/trade from a beep alone. See EVENTS.md for ROS integration.
"""
from dataclasses import dataclass, field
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


# A track on a known cinder block is the block face, not a robot. Blocks never move, so a STILL track counts as the
# block within block_still_margin_m of its footprint (grass 12-11: referee-style placement and the LiDAR seeing only
# the near face put block tracks 0.3-0.6 m off the map spot, and the Hunter shot a block). A track that has really
# moved (> move_speed for move_s) keeps the tight margin: a fleeing robot next to a block stays a robot.
BLOCK_STILL_MARGIN_M=.6


def on_block_track(t, blocks, margin=.1, still_margin=BLOCK_STILL_MARGIN_M, move_speed=.25, move_s=1.):
    """True if track t sits on a block (x, y, yaw, length, width) footprint grown by margin, or by still_margin
    while t is still (not faster than move_speed for move_s)."""
    moving=math.hypot(t.vx,t.vy)>move_speed and t.moving_for>=move_s
    m=margin if moving else max(margin,still_margin)
    for bx,by,byaw,bl,bw in blocks:
        dx,dy=t.x-bx,t.y-by;c,s=math.cos(byaw),math.sin(byaw)
        if abs(c*dx+s*dy)<=bl/2+m and abs(-s*dx+c*dy)<=bw/2+m:return True
    return False


def rear_input(value):
    """Observation.rear_robot_m from the game inputs: a finite non-negative range, else None (no rear guard data)."""
    try:
        value=float(value)
    except (TypeError,ValueError):
        return None
    return value if math.isfinite(value) and value>=0 else None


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
    rear_robot_m: float|None=None   # rear camera: gap to the nearest robot behind; None = no fresh frame, inf = clear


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
