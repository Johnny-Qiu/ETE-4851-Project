"""Capture a stationary Event 3 opponent range sweep through simq, with no ROS."""
import argparse
import hashlib
from itertools import product
import json
import math
import os
from pathlib import Path
import sys

from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from PIL import Image, ImageChops

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent / 'runtime'))
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_description'))
from event3_scenarios import friday_scenario
from robot_description.camera_geometry import calibrate_simulator_image


SCENE = ROOT / 'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'
RANGES_M = (0.5, 1, 2, 3, 4, 5, 6, 8, 10, 12)
HEIGHTS_M = (0.17, 0.30)
VIEWS_DEG = ((0, 0), (20, 45), (-20, -45))
LAYOUT_SEED = 1


def create_box(sim, alias, dimensions, color):
    box = sim.createPrimitiveShape(sim.primitiveshape_cuboid, dimensions, 0)
    sim.setObjectAlias(box, alias)
    sim.setObjectInt32Param(box, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(box, sim.shapeintparam_respondable, 0)
    sim.setShapeColor(box, None, sim.colorcomponent_ambient_diffuse, color)
    return box


def render(sim, sensor, model):
    sim.handleVisionSensor(sensor)
    raw, resolution = sim.getVisionSensorImg(sensor)
    image = Image.frombytes('RGB', tuple(resolution), bytes(raw))
    return calibrate_simulator_image(image.transpose(Image.Transpose.FLIP_TOP_BOTTOM), model)


def projected_bbox(camera_matrix, model, center, dimensions, yaw):
    camera_pos = camera_matrix[3::4]
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    width, height = model['resolution']
    points = []
    for x, y, z in product(*[(-size / 2, size / 2) for size in dimensions]):
        world = (center[0] + cos_yaw * x - sin_yaw * y,
                 center[1] + sin_yaw * x + cos_yaw * y, center[2] + z)
        delta = [coordinate - offset for coordinate, offset in zip(world, camera_pos)]
        local_x, local_y, depth = [
            sum(camera_matrix[4 * axis + i] * delta[axis] for axis in range(3))
            for i in range(3)
        ]
        if depth <= 0:
            raise RuntimeError('A box corner is behind the camera')
        points.append((width / 2 - model['focal_x_px'] * local_x / depth,
                       height / 2 - model['focal_y_px'] * local_y / depth))
    u, v = zip(*points)
    bbox = (max(0, min(u)), max(0, min(v)), min(width, max(u)), min(height, max(v)))
    if bbox[0] >= bbox[2] or bbox[1] >= bbox[3]:
        raise RuntimeError('The projected box is outside the image')
    return bbox


def save_capture(out, image, name, camera, **truth):
    filename = f'{camera}_{name}.png'
    image.save(out / filename)
    return dict(image=filename, camera=camera, **truth)


def capture(sim, out):
    body = sim.getObject('/AGV')
    base = sim.getObject('/AGV/base_link')
    # Stage base_link at the origin with the event field's ground at z=0.
    world_base = sim.buildMatrix([0., 0., 0.], [0., 0., 0.])
    base_body = sim.getObjectMatrix(body, base)
    sim.setObjectMatrix(body, sim.handle_world, sim.multiplyMatrices(world_base, base_body))
    cfg = sim.unpackTable(sim.readCustomDataBlock(body, 'LYRICAL_CONFIG'))
    models = cfg['cameraModels']
    sensors = {name: sim.getObject(f'/AGV/base_link/camera_{name}') for name in ('front', 'rear')}
    bare = {name: render(sim, sensor, models[name]) for name, sensor in sensors.items()}
    records = []
    fixture = {}
    for name, image in bare.items():
        records.append(save_capture(out, image, 'empty_field', name, layout='field',
                                    range_m=None, bbox_xyxy=None))

    for height in HEIGHTS_M:
        opponent = friday_scenario('hunter', LAYOUT_SEED, height)['opponent']
        dimensions = [opponent[key] for key in ('length_m', 'width_m', 'height_m')]
        fixture[height] = dimensions
        # Match the scripted opponent's ambient-diffuse color in event_match.py.
        box = create_box(sim, f'ScriptedOpponent{round(100 * height):02d}', dimensions, [.2, .3, .8])
        for name, sensor in sensors.items():
            model = models[name]
            matrix = sim.getObjectMatrix(sensor, sim.handle_world)
            lens_x, lens_y, _ = matrix[3::4]
            heading = math.atan2(matrix[6], matrix[2])
            for distance, (bearing, relative_yaw) in product(RANGES_M, VIEWS_DEG):
                angle = heading + math.radians(bearing)
                yaw = heading + math.radians(relative_yaw)
                center = (lens_x + distance * math.cos(angle),
                          lens_y + distance * math.sin(angle), height / 2)
                sim.setObjectPosition(box, sim.handle_world, list(center))
                sim.setObjectOrientation(box, sim.handle_world, [0., 0., yaw])
                image = render(sim, sensor, model)
                bbox = projected_bbox(matrix, model, center, dimensions, yaw)
                rendered_bbox = ImageChops.difference(image, bare[name]).getbbox()
                if rendered_bbox is None or max(abs(a - b) for a, b in zip(bbox, rendered_bbox)) > 4:
                    raise RuntimeError(
                        f'{name} {distance} m {height} m high, bearing {bearing}: '
                        f'projected bbox {bbox} differs from rendered change {rendered_bbox}'
                    )
                tag = f'{distance:g}m_h{round(100 * height):02d}_b{bearing:+03d}'
                records.append(save_capture(
                    out, image, tag, name, layout='field', range_m=distance, height_m=height,
                    bearing_deg=bearing, yaw_deg=relative_yaw, bbox_xyxy=bbox,
                    rendered_bbox_xyxy=rendered_bbox,
                ))
        # Stage the fixture outside the render area before the next height or control.
        sim.setObjectPosition(box, sim.handle_world, [0., 0., -2.])

    scenario = friday_scenario('hunter', LAYOUT_SEED, HEIGHTS_M[0])
    for index, cover in enumerate(scenario['covers']):
        size = [cover[key] for key in ('length_m', 'width_m', 'height_m')]
        box = create_box(sim, f'ScenarioCover{index}', size, [.4, .4, .4])
        sim.setObjectPosition(box, sim.handle_world, [cover['x'], cover['y'], size[2] / 2])
        sim.setObjectOrientation(box, sim.handle_world, [0., 0., cover['yaw']])
    for name, sensor in sensors.items():
        image = render(sim, sensor, models[name])
        if ImageChops.difference(image, bare[name]).getbbox() is None:
            raise RuntimeError(f'{name} did not render the cover blocks in the control image')
        records.append(save_capture(out, image, 'empty_covers', name, layout=scenario['block_layout'],
                                    range_m=None, bbox_xyxy=None))
    return dict(
        schema_version=1, records=records, box_dimensions_xyz_m=fixture, camera_models=models,
        range_definition='Horizontal distance from the camera lens to the box centre',
        bearing_definition='Camera-relative horizontal angle, positive to image left',
        bbox_definition='Upright calibrated image xyxy, projected from all eight corners and clipped',
        control_layout_seed=LAYOUT_SEED, scene=SCENE.relative_to(ROOT).as_posix(),
        scene_sha256=hashlib.sha256(SCENE.read_bytes()).hexdigest(),
        camera_geometry_sha256=cfg['source_camera_geometry_sha256'],
        queue_job=os.environ['SIMQ_JOB'],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='New directory for images and manifest')
    args = parser.parse_args()
    if not os.environ.get('SIMQ_JOB'):
        parser.error('Run this capture with simq submit --priority -1')
    client = RemoteAPIClient(host='127.0.0.1', port=23010)
    client.timeout = 30
    sim = client.require('sim')
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError('The dedicated queued simulator must be stopped')
    previous = Path(sim.getStringParam(sim.stringparam_scene_path_and_name))
    restore = previous if previous.is_file() else SCENE
    args.output.mkdir(parents=True, exist_ok=False)
    try:
        sim.loadScene(str(SCENE))
        manifest = capture(sim, args.output)
    finally:
        sim.loadScene(str(restore))
    manifest_path = args.output / 'manifest.json'
    manifest_path.write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    print(f"Captured {len(manifest['records'])} images; manifest: {manifest_path}", flush=True)


if __name__ == '__main__':
    main()
