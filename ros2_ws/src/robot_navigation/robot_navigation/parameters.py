"""Resolve geometry placeholders only; no tuning or assumed lock angle."""
import argparse
import json
import math
from pathlib import Path
import yaml
from robot_description.geometry import load_geometry, turning_radius


def render(template, geometry, cad, surface=None):
    radius=turning_radius(geometry)  # Must raise before using a Nav2 default radius.
    # Entire wheel disk sweep about the CAD steering pivot, including spindle offset.
    wheel_halfwidth=cad['wheel_width_m']/2
    half_x=geometry['wheelbase_m']/2+math.hypot(geometry['wheel_radius_m'],wheel_halfwidth)
    inboard=max(abs(v['wheel_offset'][1]) for v in cad['kinematics'].values())
    half_y=geometry['track_width_m']/2-inboard+math.hypot(geometry['wheel_radius_m'],wheel_halfwidth+inboard)
    half_x=max(half_x,cad['fixed_bounds_abs'][0]);half_y=max(half_y,cad['fixed_bounds_abs'][1])
    footprint=json.dumps([[half_x,half_y],[half_x,-half_y],[-half_x,-half_y],[-half_x,half_y]])
    def resolve(v):
        if isinstance(v,dict):return {k:resolve(x) for k,x in v.items()}
        if isinstance(v,list):return [resolve(x) for x in v]
        if v=='UNMEASURED_LOCK_RADIUS_M':return radius
        if v=='GEOMETRY_TOP_SPEED_MPS':return geometry['top_speed_mps_measured']
        if v=='CAD_GENERATED_FOOTPRINT':return footprint
        return v
    result=resolve(yaml.safe_load(template))
    if surface is not None:
        if surface not in ('pavement','grass'):raise ValueError('Unknown surface')
        maximum=geometry['drive_calibration'][surface]['throttle_speed_mps'][-1][1]
        controller=result['controller_server']['ros__parameters']['FollowPath']
        controller['vx_max']=maximum;controller['vx_min']=-maximum
    return result


def main():
    p=argparse.ArgumentParser()
    for key in ('geometry','template','cad-manifest','output'):p.add_argument('--'+key,required=True)
    p.add_argument('--surface',choices=['grass','pavement'],default='grass')
    args=p.parse_args()
    try:data=render(Path(args.template).read_text(),load_geometry(args.geometry),json.loads(Path(args.cad_manifest).read_text()),args.surface)
    except ValueError as exc:p.exit(2,str(exc)+'\n')
    Path(args.output).write_text(yaml.safe_dump(data,sort_keys=False))


if __name__=='__main__':main()
