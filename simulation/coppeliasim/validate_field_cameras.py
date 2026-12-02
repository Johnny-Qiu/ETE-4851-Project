"""Bounded native field rope/camera audit. Requires a stopped dedicated sim.

Only ephemeral robot staging; no saved scene/model/source changes.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

from PIL import Image
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/robot_description'))
from robot_description.camera_geometry import load_cameras,simulator_camera_matrix
from robot_description.geometry import sha256


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--port',type=int,default=23010);a=p.parse_args()
    out=Path(a.output).resolve();out.mkdir(parents=True,exist_ok=True)
    s=RemoteAPIClient(port=a.port).require('sim')
    if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped; never run during match batch')
    previous=s.getStringParam(s.stringparam_scene_path_and_name)
    if not previous:raise RuntimeError('Previously open scene must be saved')
    scene=ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'
    before=hashlib.sha256(scene.read_bytes()).hexdigest()
    camera_file=ROOT/'johnny/config/camera_geometry.json';mounts_file=ROOT/'simulation/coppeliasim/config/camera_mounts.json'
    cameras=load_cameras(camera_file,mounts_file);checks={};captures={};ropes=[]
    def stop():
        if s.getSimulationState()!=s.simulation_stopped:s.stopSimulation();s.setStepping(False)
        while s.getSimulationState()!=s.simulation_stopped:time.sleep(.01)
    try:
        s.loadScene(str(scene));body=s.getObject('/AGV');base=s.getObject('/AGV/base_link')
        cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'))
        for h in s.getObjectsInTree(s.handle_scene,s.sceneobject_shape,0):
            if not s.getObjectAlias(h).startswith('RopeMarking'):continue
            # CoppeliaSim's oriented bounding-box frame differs from the shape
            # frame for thin imported meshes. Transform actual mesh vertices.
            matrix=s.getObjectMatrix(h,-1);vertices,_,_=s.getShapeMesh(h)
            world=[[sum(matrix[4*i+j]*vertices[k+j] for j in range(3))+matrix[4*i+3] for i in range(3)] for k in range(0,len(vertices),3)]
            ropes.append(dict(alias=s.getObjectAlias(h),world_bounds=[[min(p[i] for p in world) for i in range(3)],[max(p[i] for p in world) for i in range(3)]],
                respondable=bool(s.getObjectInt32Param(h,s.shapeintparam_respondable))))
        checks['outer_and_inner_rope_meshes']=len(ropes)==2
        checks['visual_rope_not_a_physical_wall']=bool(ropes) and all(not r['respondable'] for r in ropes)
        checks['camera_source_fingerprints']=cfg['source_camera_geometry_sha256']==sha256(camera_file) and cfg['source_camera_mounts_sha256']==sha256(mounts_file)
        outer=max(r['world_bounds'][1][0] for r in ropes)
        for name,cam in cameras.items():
            s.loadScene(str(scene));body=s.getObject('/AGV');base=s.getObject('/AGV/base_link');sensor=s.getObject('/AGV/base_link/camera_'+name)
            actual=s.getObjectMatrix(sensor,base)
            checks[name+'_lens_mount']=max(abs(x-y) for x,y in zip(actual,simulator_camera_matrix(cam)))<1e-6
            checks[name+'_fov']=abs(s.getObjectFloatParam(sensor,s.visionfloatparam_perspective_angle)-cam['horizontal_fov_rad'])<1e-6
            # Front looks east at outer rope; rear looks west at the same mesh.
            target=outer if name=='front' else -outer
            lens_distance=1.  # Explicit QA staging distance, not a robot fact.
            base_x=target-cam['direction']*lens_distance-cam['xyz'][0]
            relative=s.getObjectMatrix(body,base)
            s.setObjectMatrix(body,-1,s.multiplyMatrices(s.buildMatrix([base_x,0.,0.],[0.,0.,0.]),relative))
            s.writeCustomDataBlock(body,'SENSOR_OPTIONS',s.packTable(dict(images=True,cameraHz=5,visualize=False)))
            s.setStepping(True);s.startSimulation()
            for _ in range(45):s.step()
            raw,res=s.getVisionSensorImg(sensor)
            picture=Image.frombytes('RGB',tuple(res),bytes(raw)).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
            picture.save(out/f'field_rope_{name}.png')
            # Test pixels around the projection of actual rope top/centre.
            height=max(r['world_bounds'][1][2] for r in ropes)
            matrix=s.getObjectMatrix(sensor,-1);point=[target,0.,height]
            delta=[point[i]-matrix[4*i+3] for i in range(3)]
            local=[sum(matrix[4*i+j]*delta[i] for i in range(3)) for j in range(3)]
            row=round(res[1]/2-cam['focal_length_px']*local[1]/local[2])
            roi=picture.crop((0,max(0,min(res[1],row-10)),res[0],max(0,min(res[1],row+11))))
            data=roi.tobytes();pixels=[data[i:i+3] for i in range(0,len(data),3)]
            yellow=sum(r>100 and g>100 and b<80 for r,g,b in pixels)
            columns=len(set(i%res[0] for i,(r,g,b) in enumerate(pixels) if r>100 and g>100 and b<80))
            checks[name+'_upright_640x360']=res==cam['resolution']
            checks[name+'_rope_visible_at_expected_row']=0<row<res[1] and columns>.6*res[0]
            contact=s.callScriptFunction('bridgeExchange',s.getObject('/AGV/LyricalSensors'),None,None)
            checks[name+'_no_fixture_contacts']=contact['collision_steps']==0
            captures[name]=dict(lens_to_rope_m=lens_distance,expected_rope_row=row,yellow_pixels_in_projected_roi=yellow,yellow_columns_in_projected_roi=columns,
                image=str(out/f'field_rope_{name}.png'),base_x=base_x)
            stop()
        checks['saved_scene_unchanged']=hashlib.sha256(scene.read_bytes()).hexdigest()==before
        result=dict(passed=all(checks.values()),checks=checks,ropes=ropes,captures=captures,cameras=cameras,scene_sha256=before,
            limits='Rope mesh dimensions from supplied STL, yellow is configured visualization colour, not field colour/diameter measurement. Intrinsics provisional pending J19; real footage J14 pending. Black race tape separately validated in race_course_native/probe and rendered PNGs; real detector tile-joint failure retained.')
        (out/'field_cameras.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    finally:stop();s.loadScene(previous)
    if not result['passed']:raise SystemExit(1)


if __name__=='__main__':main()
