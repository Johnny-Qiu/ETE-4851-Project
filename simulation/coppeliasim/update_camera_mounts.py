"""Patch only camera poses/projections in an existing calibrated AGV scene.

Run with a stopped dedicated simulator. Restores the previously open saved scene
after patching. Does not run the physics builder or reset calibrated plant data.
"""
from pathlib import Path
import argparse,json,math,sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/robot_description'))
from robot_description.camera_geometry import load_cameras,simulator_camera_matrix,optical_rpy
from robot_description.description import generate
from robot_description.geometry import load_geometry,load_mount,sha256


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=23010)
    args=p.parse_args()
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    s=RemoteAPIClient(port=args.port).require('sim')
    assert s.getSimulationState()==s.simulation_stopped
    previous=s.getStringParam(s.stringparam_scene_path_and_name)
    assert previous,'Save the open scene before camera patching'
    here=Path(__file__).resolve().parent;scene=here/'scenes/AGV_Events34_Lyrical.ttt'
    geometry=ROOT/'johnny/config/camera_geometry.json';mounts=here/'config/camera_mounts.json'
    cameras=load_cameras(geometry,mounts)
    old_hash=sha256(scene)
    report={'cameras':cameras,'previous_scene_sha256':old_hash,'projection_status':'provisional_until_J19','physics_rerun':False}
    try:
        s.loadScene(str(scene));body=s.getObject('/AGV');base=s.getObject('/AGV/base_link')
        camera_handles={s.getObject('/AGV/base_link/camera_'+name) for name in cameras}
        def other_objects():
            state=[]
            for h in s.getObjectsInTree(s.handle_scene,s.handle_all,0):
                if h in camera_handles:continue
                row=[h,s.getObjectAlias(h),s.getObjectParent(h),s.getObjectPose(h,s.handle_world)]
                if s.getObjectType(h)==s.sceneobject_shape:
                    row.extend([s.getShapeMass(h),s.getObjectInt32Param(h,s.shapeintparam_static),s.getObjectInt32Param(h,s.shapeintparam_respondable)])
                state.append(row)
            return state
        before=other_objects()
        manifest_path=ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json'
        manifest=json.loads(manifest_path.read_text())
        for name,cam in cameras.items():
            h=s.getObject('/AGV/base_link/camera_'+name)
            s.setObjectMatrix(h,base,simulator_camera_matrix(cam))
            s.setObjectInt32Param(h,s.visionintparam_resolution_x,cam['resolution'][0]);s.setObjectInt32Param(h,s.visionintparam_resolution_y,cam['resolution'][1])
            s.setObjectFloatParam(h,s.visionfloatparam_perspective_angle,cam['horizontal_fov_rad'])
            actual=s.getObjectPosition(h,base)
            assert all(abs(actual[i]-cam['xyz'][i])<1e-7 for i in range(3))
            assert abs(s.getObjectFloatParam(h,s.visionfloatparam_perspective_angle)-cam['horizontal_fov_rad'])<1e-6
            manifest['camera_mounts']['camera_'+name]={'xyz':cam['xyz'],'rpy':optical_rpy(cam),'projection':cam}
        assert before==other_objects(),'A non-camera object or physical property changed'
        cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'))
        cfg.update(cameraModels=cameras,cameraFovDegrees=math.degrees(cameras['front']['horizontal_fov_rad']),source_camera_geometry_sha256=sha256(geometry),source_camera_mounts_sha256=sha256(mounts))
        s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(cfg))
        s.saveScene(str(scene));manifest_path.write_text(json.dumps(manifest,indent=2)+'\n')
        urdf=generate(load_geometry(ROOT/'johnny/config/robot_geometry.json'),load_mount(ROOT/'johnny/config/lidar_mount.json'),manifest)
        (ROOT/'ros2_ws/src/robot_description/urdf/agv.urdf').write_text(urdf,encoding='utf-8')
        report.update(scene_sha256=sha256(scene),non_camera_objects_unchanged=True,source_camera_geometry_sha256=sha256(geometry),source_camera_mounts_sha256=sha256(mounts))
        (here/'reports/camera_mounts.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    finally:
        s.loadScene(previous)


if __name__=='__main__':main()
