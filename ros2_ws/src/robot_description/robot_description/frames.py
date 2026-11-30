"""REP-103 camera link/optical conversion using only the standard library."""
import math


def rotation(rpy):
    r,p,y=rpy
    cr,sr=math.cos(r),math.sin(r)
    cp,sp=math.cos(p),math.sin(p)
    cy,sy=math.cos(y),math.sin(y)
    return [[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
            [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],
            [-sp,cp*sr,cp*cr]]


def camera_link_rpy(optical_rpy):
    optical=rotation(optical_rpy)
    # link +X = optical +Z; link +Y = optical -X; link +Z = optical -Y.
    r=[[row[2],-row[0],-row[1]] for row in optical]
    horizontal=math.hypot(r[0][0],r[1][0])
    pitch=math.atan2(-r[2][0],horizontal)
    if horizontal>1e-10:
        return [math.atan2(r[2][1],r[2][2]),pitch,math.atan2(r[1][0],r[0][0])]
    return [math.atan2(-r[1][2],r[1][1]),pitch,0.]