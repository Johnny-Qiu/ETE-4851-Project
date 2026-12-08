"""Verify saved scene mounts and the native LiDAR return from a 17 cm box."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_description'))
from robot_description.camera_geometry import load_cameras, simulator_camera_matrix
from robot_description.geometry import load_mount, sha256

BOX_SIZE_M = (0.4, 0.25, 0.17)
FORMER_PLANE_M = 0.188
RANGE_TOLERANCE_M = 0.01


def configuration(sim, body):
    return sim.unpackTable(sim.readCustomDataBlock(body, 'LYRICAL_CONFIG'))


def audit_scene(sim, scene, lidar_mount, cameras, source_hashes):
    sim.loadScene(str(scene))
    base = sim.getObject('/AGV/base_link')
    cfg = configuration(sim, sim.getObject('/AGV'))
    checks = {'source_hashes_match': all(cfg.get(key) == value for key, value in source_hashes.items()),
              'lidar_mount_matches': all(cfg['lidar'].get(key) == value for key, value in lidar_mount.items())}
    observations = {}
    for name, camera in cameras.items():
        handle = sim.getObject('/AGV/base_link/camera_' + name)
        matrix = sim.getObjectMatrix(handle, base)
        target_matrix = simulator_camera_matrix(camera)
        pose_error = max(abs(a - b) for a, b in zip(matrix, target_matrix, strict=True))
        fov = sim.getObjectFloatParam(handle, sim.visionfloatparam_perspective_angle)
        resolution = [sim.getObjectInt32Param(handle, key) for key in
                      (sim.visionintparam_resolution_x, sim.visionintparam_resolution_y)]
        # Lua tables omit optional projection fields whose source value is None.
        model = {key: value for key, value in camera.items() if value is not None}
        checks[name + '_camera_matches'] = (
            cfg['cameraModels'][name] == model and pose_error < 1e-7 and
            abs(fov - camera['render_horizontal_fov_rad']) < 1e-6 and resolution == camera['resolution'])
        observations[name] = {'pose_matrix_max_error': pose_error, 'actual_render_fov_rad': fov,
                              'actual_resolution': resolution}
    return {'scene_sha256': sha256(scene), 'lidar_z_m': cfg['lidar']['z_m'], 'camera_observations': observations,
            'checks': checks, 'passed': all(checks.values())}


def scan_sweep(sim, scene, plane_m=None):
    sim.loadScene(str(scene))
    body = sim.getObject('/AGV')
    base = sim.getObject('/AGV/base_link')
    cfg = configuration(sim, body)
    mount = cfg['lidar']
    if plane_m is not None:
        mount['z_m'] = plane_m
        sim.writeCustomDataBlock(body, 'LYRICAL_CONFIG', sim.packTable(cfg))
    sim.writeCustomDataBlock(body, 'SENSOR_OPTIONS', sim.packTable({'images': False, 'visualize': False}))
    target = sim.createPrimitiveShape(sim.primitiveshape_cuboid, BOX_SIZE_M, 0)
    sim.setObjectAlias(target, 'ShortOpponentScanFixture')
    sim.setObjectInt32Param(target, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(target, sim.shapeintparam_respondable, 1)
    sim.setObjectPosition(target, sim.handle_world, [0., 0., -2.])
    sim.setStepping(True)
    sim.startSimulation()
    try:
        for _ in range(round(1. / sim.getSimulationTimeStep())):
            sim.step()
        scan = sim.unpackTable(sim.readCustomDataBlock(body, 'SCAN'))
        center_bin = round(-scan['angleMin'] / scan['angleIncrement'])
        clear_range = scan['ranges'][center_bin]
        bearing = mount['resolved_yaw_rad']
        forward = [math.cos(bearing), math.sin(bearing), 0.]
        rows = []
        for distance in range(1, 11):
            matrix = sim.getObjectMatrix(base, sim.handle_world)
            origin_local = [mount[f'{axis}_m'] for axis in 'xyz']
            origin = sim.multiplyVector(matrix, origin_local)
            tip = sim.multiplyVector(matrix, [x + y for x, y in zip(origin_local, forward, strict=True)])
            direction = [x - y for x, y in zip(tip, origin, strict=True)]
            horizontal = math.hypot(*direction[:2])
            planar = [axis / horizontal for axis in direction[:2]]
            center = [origin[i] + planar[i] * (distance + BOX_SIZE_M[0] / 2) for i in range(2)]
            sim.setObjectOrientation(target, sim.handle_world, [0., 0., math.atan2(planar[1], planar[0])])
            sim.setObjectPosition(target, sim.handle_world, center + [BOX_SIZE_M[2] / 2])
            old_stamp = scan['time']
            for _ in range(math.ceil(0.2 / sim.getSimulationTimeStep())):
                sim.step()
                scan = sim.unpackTable(sim.readCustomDataBlock(body, 'SCAN'))
                if scan['time'] > old_stamp:
                    break
            else:
                raise RuntimeError('No new native SCAN sample received')
            expected = distance / horizontal
            observed = scan['ranges'][center_bin]
            hit = abs(observed - expected) <= RANGE_TOLERANCE_M and abs(clear_range - expected) > RANGE_TOLERANCE_M
            rows.append({'face_horizontal_range_m': distance, 'expected_ray_range_m': expected,
                         'center_bin_range_m': observed, 'ray_height_at_face_m': origin[2] + expected * direction[2],
                         'scan_time_s': scan['time'], 'hit': hit})
        return {'scan_plane_m': mount['z_m'], 'clear_center_bin_range_m': clear_range, 'ranges': rows}
    finally:
        sim.stopSimulation()
        sim.setStepping(False)
        while sim.getSimulationState() != sim.simulation_stopped:
            time.sleep(0.02)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=23010)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    sim = RemoteAPIClient(port=args.port).require('sim')
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError('Dedicated simulator must be stopped')

    sources = ROOT / 'johnny/config'
    lidar_file = sources / 'lidar_mount.json'
    camera_file = sources / 'camera_geometry.json'
    camera_mounts = HERE / 'config/camera_mounts.json'
    geometry_file = sources / 'robot_geometry.json'
    lidar = load_mount(lidar_file)
    cameras = load_cameras(camera_file, camera_mounts, geometry_file)
    source_hashes = {'source_lidar_sha256': sha256(lidar_file), 'source_geometry_sha256': sha256(geometry_file),
                     'source_camera_geometry_sha256': sha256(camera_file),
                     'source_camera_mounts_sha256': sha256(camera_mounts)}
    scene_dir = HERE / 'scenes'
    events = scene_dir / 'AGV_Events34_Lyrical.ttt'
    try:
        scenes = {scene.name: audit_scene(sim, scene, lidar, cameras, source_hashes)
                  for scene in [events, *sorted(scene_dir.glob('AGV_Race_*.ttt'))]}
        current = scan_sweep(sim, events)
        former = scan_sweep(sim, events, FORMER_PLANE_M)
    finally:
        sim.loadScene(str(events))

    passed = (all(result['passed'] for result in scenes.values()) and
              all(row['hit'] for row in current['ranges']) and not any(row['hit'] for row in former['ranges']))
    report = {'passed': passed, 'source_hashes': source_hashes, 'source_camera_models': cameras,
              'scenes': scenes, 'box_size_m': BOX_SIZE_M,
              'range_tolerance_m': RANGE_TOLERANCE_M, 'saved_scene_sweep': current, 'former_plane_control': former,
              'scope': 'Native center-beam scan at rest on flat simulated grass. Range is from laser to box face.'}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({'passed': passed, 'scene_mounts_match': {key: val['passed'] for key, val in scenes.items()},
                      'hits_at_saved_height': sum(row['hit'] for row in current['ranges']),
                      'hits_at_former_height': sum(row['hit'] for row in former['ranges'])}))
    if not passed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
