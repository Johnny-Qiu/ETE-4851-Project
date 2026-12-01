"""Infer oriented U-post opening poses from the actual competition STL."""
from pathlib import Path
import json
import math
import numpy as np
from scipy.spatial import ConvexHull
import trimesh


def extract(path):
    field=trimesh.load(path,force='mesh')
    posts=[]
    for component in field.split(only_watertight=False):
        mesh=component.copy();mesh.apply_scale(.0254)
        if mesh.bounds[1,2]<.05:continue
        points=mesh.vertices[:,:2]
        hull=points[ConvexHull(points).vertices]
        best=None
        for a,b in zip(hull,np.roll(hull,-1,axis=0)):
            u=(b-a)/np.linalg.norm(b-a);v=np.array([-u[1],u[0]])
            axes=np.column_stack([u,v]);q=points@axes;lo=q.min(0);hi=q.max(0)
            area=np.prod(hi-lo)
            if best is None or area<best[0]-1e-7:best=(area,axes,lo,hi)
        _,axes,lo,hi=best
        depth=int(np.argmin(hi-lo));width=1-depth
        center=axes@((lo+hi)/2)
        candidates=[]
        for direction in (-1,1):
            normal=axes[:,depth]*direction
            opening=center+normal*(hi[depth]-lo[depth])/2
            _,distance,_=trimesh.proximity.closest_point_naive(mesh,[[*opening,.10]])
            candidates.append((float(distance[0]),normal,opening))
        clearance,normal,opening=max(candidates,key=lambda r:r[0])
        if clearance<.1:raise ValueError('No clear opening found in U-post mesh')
        yaw=math.atan2(-normal[1],-normal[0])
        posts.append(dict(id=f'post_{len(posts)+1}',center=center.tolist(),
                          opening=opening.tolist(),outward=normal.tolist(),yaw=yaw,
                          width_m=float(hi[width]-lo[width]),depth_m=float(hi[depth]-lo[depth]),
                          pocket_width_m=.4064,pocket_depth_m=.2032,
                          opening_midpoint_clearance_m=clearance,
                          staging=[*(opening+normal*.8),yaw],
                          source='STL oriented bounds + opening midpoint to mesh distance; colours/tags unassigned'))
    if len(posts)!=4:raise ValueError('Expected four U-posts')
    return posts


if __name__=='__main__':
    root=Path(__file__).resolve().parents[2]
    posts=extract(Path(__file__).parent/'assets/grass_games_map.stl')
    target=root/'ros2_ws/src/robot_navigation/config/event_posts.json'
    target.write_text(json.dumps(posts,indent=2))
    print(json.dumps(posts,indent=2))
