"""Generate a valid URDF. Unknown steering is explicitly locked for inspection."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from .geometry import load_geometry, load_mount, lock_angle, UnmeasuredGeometry, steering_joint_limit
from .frames import camera_link_rpy


def child(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})


def generate(geometry, mount, cad):
    robot = ET.Element('robot', name='agv')
    try:
        lock = lock_angle(geometry)
    except UnmeasuredGeometry:
        lock = 0.0
        robot.append(ET.Comment('UNMEASURED steering lock: zero-range inspection joints; NOT a measured zero-degree lock. Navigation is gated separately.'))
    base = child(robot, 'link', name='base_link')
    # CAD is visual geometry only; measured wheelbase/track override its mounting positions.
    for asset in cad['fixed_visuals']:
        visual = child(base, 'visual', name=asset['name'])
        child(visual, 'origin', xyz=' '.join(map(str, asset['origin'])), rpy='0 0 0')
        child(child(visual, 'geometry'), 'mesh', filename='package://robot_description/meshes/' + asset['file'])
    for axle, sx in [('front', 1), ('rear', -1)]:
        for side, sy in [('left', 1), ('right', -1)]:
            name = axle + '_' + side
            child(robot, 'link', name=name + '_knuckle')
            joint = child(robot, 'joint', name=name + '_steer', type='revolute')
            child(joint, 'parent', link='base_link'); child(joint, 'child', link=name + '_knuckle')
            offset = cad['kinematics'][name]['wheel_offset']
            pivot = [sx*geometry['wheelbase_m']/2-offset[0], sy*geometry['track_width_m']/2-offset[1], geometry['wheel_radius_m']-offset[2]]
            child(joint, 'origin', xyz=' '.join(map(str,pivot)), rpy='0 0 0')
            child(joint, 'axis', xyz='0 0 1')
            # Ideal inner/outer Ackermann conversion, not a new measured angle.
            bound=steering_joint_limit(geometry,pivot[1]) if lock else 0.
            child(joint, 'limit', lower=-bound, upper=bound, effort=0, velocity=0)
            # URDF is for transforms/rendering, not an effort-controlled dynamics model.
            wheel = child(robot, 'link', name=name + '_wheel')
            v = child(wheel, 'visual'); child(v, 'origin', xyz='0 0 0', rpy='0 0 0')
            child(child(v, 'geometry'), 'mesh', filename='package://robot_description/meshes/' + cad['wheel_visuals'][name])
            joint = child(robot, 'joint', name=name + '_wheel_joint', type='continuous')
            child(joint, 'parent', link=name + '_knuckle'); child(joint, 'child', link=name + '_wheel')
            child(joint, 'origin', xyz=' '.join(map(str,offset)), rpy='0 0 0')
            child(joint, 'axis', xyz='0 1 0')
    mounts = [('laser', [mount[k] for k in ('x_m', 'y_m', 'z_m')], [math.pi if mount['upside_down'] else 0, 0, mount['resolved_yaw_rad']])]
    mounts += [('imu_link', [0, 0, 0], [math.pi, 0, 0])]
    for name, pose in cad['camera_mounts'].items():
        mounts.append((name, pose['xyz'], camera_link_rpy(pose['rpy'])))
    robot.append(ET.Comment('IMU position/raw axes remain provisional; camera lens positions follow tape measurements, projection remains provisional until J19. Do not duplicate hardware TF publishers.'))
    for name, xyz, rpy in mounts:
        child(robot, 'link', name=name)
        joint = child(robot, 'joint', name=name + '_mount', type='fixed')
        child(joint, 'parent', link='base_link'); child(joint, 'child', link=name)
        child(joint, 'origin', xyz=' '.join(map(str, xyz)), rpy=' '.join(map(str, rpy)))
    for name in cad['camera_mounts']:
        child(robot, 'link', name=name+'_optical')
        joint=child(robot, 'joint', name=name+'_optical_mount', type='fixed')
        child(joint, 'parent', link=name);child(joint, 'child', link=name+'_optical')
        child(joint, 'origin', xyz='0 0 0', rpy=f'{-math.pi/2} 0 {-math.pi/2}')
    ET.indent(robot)
    return '<?xml version="1.0"?>\n' + ET.tostring(robot, encoding='unicode') + '\n'


def main():
    parser = argparse.ArgumentParser()
    for option in ('geometry', 'lidar-mount', 'cad-manifest', 'output'):
        parser.add_argument('--' + option, required=True)
    parser.add_argument('--calibration')
    args = parser.parse_args()
    text = generate(load_geometry(args.geometry), load_mount(args.lidar_mount, args.calibration), json.loads(Path(args.cad_manifest).read_text()))
    Path(args.output).write_text(text, encoding='utf-8')


if __name__ == '__main__':
    main()
