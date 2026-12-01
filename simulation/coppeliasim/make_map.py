"""Rasterize only elevated STL block surfaces; preserve the open U channels."""
from pathlib import Path
import json


def main():
    import trimesh
    from PIL import Image,ImageDraw
    import yaml
    here=Path(__file__).resolve().parent
    mesh=trimesh.load(here/'assets/grass_games_map.stl',force='mesh')
    resolution=.05;origin=[-16.,-16.,0.];size=640
    image=Image.new('L',(size,size),254);draw=ImageDraw.Draw(image)
    triangles=0
    for triangle in mesh.triangles*.0254:
        if min(triangle[:,2])<.05:continue
        a,b,c=triangle[:,:2]
        area=abs((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))
        if area<1e-8:continue
        points=[((x-origin[0])/resolution,size-1-(y-origin[1])/resolution) for x,y,_ in triangle]
        draw.polygon(points,fill=0);triangles+=1
    target=here/'maps';target.mkdir(exist_ok=True)
    image.save(target/'events34.pgm')
    (target/'events34.yaml').write_text(yaml.safe_dump(dict(image='events34.pgm',mode='trinary',resolution=resolution,origin=origin,negate=0,occupied_thresh=.65,free_thresh=.196),sort_keys=False))
    # Closed keepout band, including all exterior cells; robot footprint inflation
    # provides additional clearance. Load the open map only for Event 4 EXIT.
    fenced=image.copy();pixels=fenced.load()
    for row in range(size):
        y=origin[1]+(size-1-row+.5)*resolution
        for col in range(size):
            x=origin[0]+(col+.5)*resolution
            if max(abs(x),abs(y))>=15.24-.5:pixels[col,row]=0
    fenced.save(target/'events34_geofence.pgm')
    (target/'events34_geofence.yaml').write_text(yaml.safe_dump(dict(image='events34_geofence.pgm',mode='trinary',resolution=resolution,origin=origin,negate=0,occupied_thresh=.65,free_thresh=.196),sort_keys=False))
    (here/'reports/map.json').write_text(json.dumps(dict(elevated_triangles_rasterized=triangles,resolution_m=resolution,rope_markings_are_not_scan_obstacles=True,border_keepout_m=.5,exit_map="events34.yaml",geofence_map="events34_geofence.yaml"),indent=2))


if __name__=='__main__':main()
