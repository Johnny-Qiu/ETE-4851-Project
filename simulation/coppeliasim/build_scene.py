"""Build the geometry-driven scene on a dedicated, stopped CoppeliaSim port.

No ROS installation is needed to build or inspect this binary scene.
"""
from pathlib import Path
import argparse
import hashlib
import json
import math
import struct
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_description'))
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_navigation'))
from robot_navigation.calibration import profile
from robot_description.geometry import load_geometry, load_mount, sha256
from robot_description.camera_geometry import load_cameras


def stl(path, vertices, indices):
    out = bytearray(b'AGV exported visual, metres'.ljust(80, b'\0'))
    out += struct.pack('<I', len(indices) // 3)
    for i in range(0, len(indices), 3):
        p = [vertices[3*j:3*j+3] for j in indices[i:i+3]]
        out += struct.pack('<12fH', 0, 0, 0, *(v for point in p for v in point), 0)
    path.write_bytes(out)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--geometry', required=True)
    parser.add_argument('--lidar-mount', required=True)
    parser.add_argument('--camera-geometry', default=str(ROOT/'johnny/config/camera_geometry.json'))
    parser.add_argument('--camera-mounts', default=str(Path(__file__).resolve().parent/'config/camera_mounts.json'))
    parser.add_argument('--calibration')
    parser.add_argument('--port', type=int, default=23010)
    parser.add_argument('--surface', choices=['grass','pavement'], default='grass')
    parser.add_argument('--steering-center-to-lock-s',type=float,help='Explicit fallback only when shared J6 measurement is null')
    parser.add_argument('--drift-deg-per-5m',type=float,default=19.,help='Signed scenario setting in measured +/-7..31 envelope; zero disables')
    args = parser.parse_args()
    camera_models = load_cameras(args.camera_geometry, args.camera_mounts, args.geometry)
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    import numpy as np
    from scipy.spatial.transform import Rotation
    import trimesh
    g = load_geometry(args.geometry); plant = profile(g,args.surface,args.steering_center_to_lock_s,args.drift_deg_per_5m); mount = load_mount(args.lidar_mount, args.calibration)
    here = Path(__file__).resolve().parent
    s = RemoteAPIClient(port=args.port).require('sim')
    assert s.getSimulationState() == s.simulation_stopped, 'Save/stop the dedicated simulator first'
    s.loadScene('')
    floor = s.getObject('/Floor', {'noError': True})
    if floor != -1: s.removeObjects(s.getObjectsInTree(floor,s.handle_all,0))
    body = s.loadModel(str(here/'assets/cad_robot_input.ttm'))
    # Replace the legacy demo controller and its CAD radius/steering lookup.
    s.removeObjects([s.getObject('/AGV/AGV_Controller')])
    old = s.unpackTable(s.readCustomDataBlock(body, 'AGV_CONFIG'))
    oldwheel = s.getObject('/AGV/FrontLeftSteer/FrontLeftKnuckleBody/FrontLeftWheel')
    base_height = s.getObjectPosition(body, -1)[2] - (s.getObjectPosition(oldwheel, -1)[2] - g['wheel_radius_m'])
    for axle, sx in [('Front',1), ('Rear',-1)]:
        for side, sy in [('Left',1), ('Right',-1)]:
            h = s.getObject('/AGV/'+axle+side+'Steer')
            p = s.getObjectPosition(h, body)
            p[0] += sx*(g['wheelbase_m']-old['wheelbase'])/2
            p[1] += sy*(g['track_width_m']-old['track'])/2
            s.setObjectPosition(h,body,p)
            s.setJointPosition(h,0);s.setJointTargetPosition(h,0)
        for suffix in ('Servo','TieRod','DragLink'):
            h=s.getObject('/AGV/'+axle+suffix);p=s.getObjectPosition(h,body)
            p[0] += sx*(g['wheelbase_m']-old['wheelbase'])/2;s.setObjectPosition(h,body,p)
    physical = [h for h in s.getObjectsInTree(body,s.sceneobject_shape,0) if s.getObjectInt32Param(h,s.shapeintparam_static)==0]
    other_mass = sum(s.getShapeMass(h) for h in physical if h!=body)
    s.setShapeMass(body,g['mass_kg']-other_mass)
    base=s.createDummy(.01);s.setObjectAlias(base,'base_link');s.setObjectParent(base,body,False);s.setObjectPosition(base,body,[0,0,-base_height])
    s.setInt32Param(s.intparam_dynamic_engine,s.physics_newton)
    s.setFloatParam(s.floatparam_simulation_time_step,.02)
    s.setBoolParam(s.boolparam_realtime_simulation,False)

    def cube(name,size,position,color,collision=True):
        h=s.createPrimitiveShape(s.primitiveshape_cuboid,size,0);s.setObjectAlias(h,name);s.setObjectPosition(h,-1,position)
        s.setObjectInt32Param(h,s.shapeintparam_static,1);s.setObjectInt32Param(h,s.shapeintparam_respondable,int(collision))
        s.setShapeColor(h,None,s.colorcomponent_ambient_diffuse,color);return h
    ground=cube('FlatGrass',[31,31,.1],[0,0,-.05],[.22,.34,.13])
    for h in physical+[ground]:
        s.setFloatProperty(h,'newton.staticFriction',1.2);s.setFloatProperty(h,'newton.kineticFriction',1.0)
    field=trimesh.load(here/'assets/grass_games_map.stl',force='mesh')
    post_bounds=[]
    for i,component in enumerate(field.split(only_watertight=False)):
        v=np.asarray(component.vertices)*.0254; collision=bool(v[:,2].max()>.05)
        if not collision:v[:,2]+=.002
        c=(v.min(0)+v.max(0))/2
        h=s.createShape(0,.3,(v-c).ravel().tolist(),np.asarray(component.faces).ravel().tolist());s.setObjectPosition(h,-1,c.tolist())
        s.setObjectAlias(h,('UPost' if collision else 'RopeMarking')+str(i));s.setObjectInt32Param(h,s.shapeintparam_static,1);s.setObjectInt32Param(h,s.shapeintparam_respondable,int(collision))
        s.setShapeColor(h,None,s.colorcomponent_ambient_diffuse,[.55,.55,.52] if collision else [.95,.85,.05])
        if collision:post_bounds.append([v.min(0).tolist(),v.max(0).tolist()])
    # Lens positions: Johnny's tape measurements. Projection: shared horizon/focal
    # model, still provisional pending J19. No 10-degree/70-degree fallbacks.
    cameras={}
    for label,sign in [('front',1),('rear',-1)]:
        camera_model=camera_models[label];pitch=camera_model['down_pitch_rad']
        h=s.createVisionSensor(1+2+4+64,[*camera_model['resolution'],0,0],[.02,20,camera_model['render_horizontal_fov_rad'],.01,0,0,.65,.75,.9,0,0])
        s.setObjectAlias(h,'camera_'+label);s.setObjectParent(h,base,False);s.setObjectPosition(h,base,camera_model['xyz'])
        z=np.array([sign*math.cos(pitch),0,-math.sin(pitch)]);x=np.array([0,sign,0]);y=np.cross(z,x)
        s.setObjectQuaternion(h,base,Rotation.from_matrix(np.column_stack([x,y,z])).as_quat().tolist())
        # ROS optical frame: x right, y down, z forward.
        rpy=Rotation.from_matrix(np.column_stack([-x,-y,z])).as_euler('xyz').tolist()
        cameras['camera_'+label]=dict(xyz=camera_model['xyz'],rpy=rpy,projection=camera_model)
    ray=s.createProximitySensor(s.proximitysensor_ray,16,1+4,[0]*8,[.04,12,0,0,0,0,0,0,0,0,0,0,.01,0,0])
    s.setObjectAlias(ray,'LidarRay');s.setObjectParent(ray,base,False)
    display=s.createVisionSensor(1+2+4+64,[128,128,0,0],[.02,20,1.,.01,0,0,0,0,0,0,0]);s.setObjectAlias(display,'LidarScanDisplay');s.setObjectParent(display,base,False);s.setObjectPosition(display,base,[0,0,-2])
    # Export actual combined tire/wheel visuals without splitting either object.
    meshdir=ROOT/'ros2_ws/src/robot_description/meshes';meshdir.mkdir(parents=True,exist_ok=True)
    fixed=[];wheels={};kinematics={};fixed_bounds=np.zeros(3);wheel_width=None
    for axle,sx in [('Front',1),('Rear',-1)]:
        for side,sy in [('Left',1),('Right',-1)]:
            tag=axle+side; steer=s.getObject('/AGV/'+tag+'Steer');wj=s.getObject('/AGV/'+tag+'Steer/'+tag+'KnuckleBody/'+tag+'Wheel')
            visual=s.getObject('/AGV/'+tag+'Steer/'+tag+'KnuckleBody/'+tag+'Wheel/'+tag+'WheelBody/'+tag+'WheelAndTireVisual')
            verts,indices,_=s.getShapeMesh(visual);m=s.getObjectMatrix(visual,base);centre=s.getObjectPosition(wj,base)
            verts=[z for i in range(0,len(verts),3) for z in np.array(s.multiplyVector(m,verts[i:i+3]))-np.array(centre)]
            wheel_width=float(np.ptp(np.array(verts).reshape(-1,3)[:,1]))
            file=tag.lower()+'.stl';stl(meshdir/file,verts,indices);name=axle.lower()+'_'+side.lower();wheels[name]=file
            pivot=s.getObjectPosition(steer,base);kinematics[name]=dict(pivot= pivot,wheel_offset=[centre[i]-pivot[i] for i in range(3)])
    for h in s.getObjectsInTree(body,s.sceneobject_shape,0):
        alias=s.getObjectAlias(h)
        if alias.endswith('WheelAndTireVisual') or s.getObjectInt32Param(h,s.shapeintparam_static)==0:continue
        verts,indices,_=s.getShapeMesh(h);m=s.getObjectMatrix(h,base)
        verts=[v for i in range(0,len(verts),3) for v in s.multiplyVector(m,verts[i:i+3])]
        fixed_bounds=np.maximum(fixed_bounds,np.abs(np.array(verts).reshape(-1,3)).max(0))
        file=alias+'.stl';stl(meshdir/file,verts,indices);fixed.append(dict(name=alias,file=file,origin=[0,0,0]))
    cad=dict(fixed_visuals=fixed,wheel_visuals=wheels,wheel_width_m=wheel_width,fixed_bounds_abs=fixed_bounds.tolist(),kinematics=kinematics,camera_mounts=cameras,source='Exported CAD visual meshes in metres; wheelbase/track overridden by shared geometry',chassis_physics_origin_height_m=base_height)
    (meshdir/'cad_manifest.json').write_text(json.dumps(cad,indent=2))
    cfg=dict(plant=plant,geometry=g,lidar=mount,steeringMeasured=g.get('steering_lock_angle_deg') is not None,baseHeight=base_height,source_geometry_sha256=sha256(args.geometry),source_lidar_sha256=sha256(args.lidar_mount),cameraHz=30,cameraFovDegrees=math.degrees(camera_models['front']['horizontal_fov_rad']),cameraModels=camera_models,source_camera_geometry_sha256=sha256(args.camera_geometry),source_camera_mounts_sha256=sha256(args.camera_mounts),simulationOnly=dict(simulationTimeStep=.02,steerPivotY=abs(kinematics['front_left']['pivot'][1]),driftCurvatureGain=1.0,wheelJointForceNm=2,steerJointForceNm=1,friction=[1.2,1.0],imuMountXYZ=[0,0,0]),postBounds=post_bounds)
    s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(cfg));s.writeCustomDataBlock(body,'AGV_CONFIG',None);s.writeCustomDataBlock(body,'AGV_COMMAND',None)
    s.setScriptStringParam(s.getObject('/AGV/AGV_PhysicsSetup'),s.scriptstringparam_text,(here/'lua/physics.lua').read_text())
    for name,file in [('LyricalBase','base.lua'),('LyricalSensors','sensors.lua')]:
        h=s.createScript(s.scripttype_simulation,(here/'lua'/file).read_text(),0,'lua');s.setObjectAlias(h,name);s.setObjectParent(h,body,True)
    camera=s.getObject('/DefaultCamera');s.setObjectPosition(camera,-1,[24,-26,32]);z=np.array([-24,26,-32.]);z/=np.linalg.norm(z);x=np.cross([0,0,1],z);x/=np.linalg.norm(x);y=np.cross(z,x);s.setObjectQuaternion(camera,-1,Rotation.from_matrix(np.column_stack([x,y,z])).as_quat().tolist())
    for yy,h,label in [(.83,s.getObject('/AGV/base_link/camera_front'),'Front bgr8 camera'),(.55,s.getObject('/AGV/base_link/camera_rear'),'Rear bgr8 camera'),(.25,display,'C1 actual front returns, 4 m rings')]:
        view=s.floatingViewAdd(.84,yy,.28,.25,1);s.adjustView(view,h,0,label)
    scene=here/'scenes/AGV_Events34_Lyrical.ttt';s.saveScene(str(scene))
    report=dict(simulation_step_s=.02,newton_dynamics_step_s=.005,geometry=g,lidar=mount,geometry_sha256=sha256(args.geometry),lidar_sha256=sha256(args.lidar_mount),scene_sha256=sha256(scene),mass_kg=sum(s.getShapeMass(h) for h in physical),post_components=len(post_bounds),steering='Measured equivalent axle lock; ideal inner/outer rolling conversion, no crab',driveline_model='Ideal per-wheel rolling speeds; individual knuckle angles and differential/contact slip are not measured',turning_radius_m=g['wheelbase_m']/(2*math.tan(math.radians(g['steering_lock_angle_deg']))),plant=plant,steering_speed_measured=plant['steering_speed_measured'],ros_runtime_tested=False)
    (here/'reports/build.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))


if __name__=='__main__':main()
