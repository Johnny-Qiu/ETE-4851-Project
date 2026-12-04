"""Independent rendered-ray check for J19 fx/fy on a stopped dedicated sim."""
import argparse
import json
from pathlib import Path
import sys
import time

from PIL import Image
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROOT=Path(__file__).resolve().parents[2]
for package in ('robot_description','robot_navigation'):
    sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from robot_description.camera_geometry import calibrate_simulator_image
from robot_navigation.bridge_math import image_bgr


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=23010);p.add_argument('--output',required=True);a=p.parse_args()
    output=Path(a.output);output.mkdir(parents=True,exist_ok=True)
    sim=RemoteAPIClient(port=a.port).require('sim')
    if sim.getSimulationState()!=sim.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    scene=ROOT/'simulation/coppeliasim/scenes/AGV_Race_QA.ttt';rows=[]
    try:
        for name in ('front','rear'):
            sim.loadScene(str(scene));body=sim.getObject('/AGV');camera=sim.getObject('/AGV/base_link/camera_'+name)
            cfg=sim.unpackTable(sim.readCustomDataBlock(body,'LYRICAL_CONFIG'));model=cfg['cameraModels'][name]
            # Put visible emissive markers on known camera rays. Neither shares
            # the image calibration function's affine calculation.
            rays=[(.2,.05,1.),(-.2,.15,1.)]
            for xyz,color in zip(rays,([1.,0.,0.],[0.,1.,0.])):
                h=sim.createPrimitiveShape(sim.primitiveshape_spheroid,[.025]*3,0)
                sim.setObjectInt32Param(h,sim.shapeintparam_static,1)
                sim.setObjectInt32Param(h,sim.shapeintparam_respondable,0)
                sim.setShapeColor(h,None,sim.colorcomponent_ambient_diffuse,color)
                sim.setShapeColor(h,None,sim.colorcomponent_emission,color)
                sim.setObjectPosition(h,camera,list(xyz))
            sim.handleVisionSensor(camera);raw,res=sim.getVisionSensorImg(camera)
            image=calibrate_simulator_image(Image.frombytes('RGB',tuple(res),image_bgr(raw,*res),'raw','BGR'),model)
            image.save(output/(name+'_rays.png'))
            for channel,xyz in enumerate(rays):
                points=[]
                for y in range(image.height):
                    for x in range(image.width):
                        rgb=image.getpixel((x,y))
                        if rgb[channel]>150 and all(rgb[i]<80 for i in range(3) if i!=channel):points.append((x,y))
                actual=[sum(p[i] for p in points)/len(points) for i in range(2)] if points else None
                expected=[image.width/2-model['focal_x_px']*xyz[0]/xyz[2],
                          image.height/2-model['focal_y_px']*xyz[1]/xyz[2]]
                error=None if actual is None else max(abs(actual[i]-expected[i]) for i in range(2))
                rows.append(dict(camera=name,ray=xyz,expected_uv=expected,actual_uv=actual,error_px=error,passed=error is not None and error<2.))
        result=dict(passed=all(r['passed'] for r in rows),checks=rows,scope='Native rendered rays after calibrated image conversion; pinhole only, no measured distortion model')
        (output/'projection.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
        if not result['passed']:raise SystemExit(1)
    finally:sim.loadScene(str(ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'))


if __name__=='__main__':main()
