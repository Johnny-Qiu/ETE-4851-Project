"""Offline acceptance: geometry authority, URDF/TF, image/scan and null gating."""
import argparse,ast,json,math,sys,tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT/'ros2_ws/src/robot_description'),str(ROOT/'ros2_ws/src/robot_navigation')]
from robot_description.geometry import load_geometry,load_mount,turning_radius,UnmeasuredGeometry
from robot_description.description import generate
from robot_navigation.parameters import render
from robot_navigation.bridge_math import image_bgr,ranges_front_only,finite_command


def main():
    p=argparse.ArgumentParser();p.add_argument('--geometry',required=True);p.add_argument('--lidar-mount',required=True);a=p.parse_args()
    g=load_geometry(a.geometry);unknown=dict(g,steering_lock_angle_deg=None);mount=load_mount(a.lidar_mount);cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text());template=(ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text();tests={}
    for name,call in [('radius_refuses_unmeasured_lock',lambda:turning_radius(unknown)),('nav2_refuses_unmeasured_lock',lambda:render(template,unknown,cad))]:
        try:call();tests[name]=False
        except UnmeasuredGeometry:tests[name]=True
    # Synthetic non-persisted fixture tests formula, never supplies a robot lock.
    fixture=dict(g,steering_lock_angle_deg=30.)
    tests['opposite_phase_effective_half_wheelbase']=math.isclose(turning_radius(fixture),g['wheelbase_m']/(2*math.tan(math.pi/6)))
    params=render(template,fixture,cad);mppi=params['controller_server']['ros__parameters']['FollowPath']
    tests['lyrical_plugin_api']=mppi['motion_model']=='ackermann' and mppi['ackermann']['plugin']=='mppi::AckermannMotionModel' and 'AckermannConstraints' not in mppi
    tests['filtered_odom_interface']=params['controller_server']['ros__parameters']['odom_topic']=='/odometry/filtered'
    text=generate(unknown,mount,cad);urdf=ET.fromstring(text);joints={e.attrib['name']:e for e in urdf.findall('joint')}
    tests['urdf_inspection_lock_explicit']='UNMEASURED steering lock' in text and all(joints[n+'_steer'].find('limit').attrib['upper']=='0.0' for n in cad['kinematics'])
    positions={}
    for name in cad['kinematics']:
        pivot=[float(v) for v in joints[name+'_steer'].find('origin').attrib['xyz'].split()];offset=[float(v) for v in joints[name+'_wheel_joint'].find('origin').attrib['xyz'].split()];positions[name]=[x+y for x,y in zip(pivot,offset)]
    tests['urdf_authoritative_wheelbase']=math.isclose(positions['front_left'][0]-positions['rear_left'][0],g['wheelbase_m'])
    tests['urdf_authoritative_track']=math.isclose(positions['front_left'][1]-positions['front_right'][1],g['track_width_m'])
    laser=joints['laser_mount'].find('origin');tests['laser_tf_ground_referenced']=[float(v) for v in laser.attrib['xyz'].split()]==[mount[k] for k in ('x_m','y_m','z_m')] and math.isclose(float(laser.attrib['rpy'].split()[0]),math.pi)
    tests['upright_bgr8_conversion']=image_bgr(bytes([1,2,3,4,5,6]),1,2)==bytes([6,5,4,3,2,1])
    scan=ranges_front_only([12.]*360,-math.pi,math.pi/180,0.,True);tests['rear_unknown_not_cleared']=math.isnan(scan[0]) and math.isinf(scan[180]) and sum(not math.isnan(v) for v in scan)==181
    tests['nonfinite_command_rejected']=not finite_command(float('nan'),0.,0.)
    links={e.attrib['name'] for e in urdf.findall('link')};tests['urdf_single_parent_tree']=len(links)==len(joints)+1 and len({j.find('child').attrib['link'] for j in joints.values()})==len(joints)
    for folder in ('robot_description','robot_navigation'):
        for file in (ROOT/'ros2_ws/src'/folder).rglob('*.py'):ast.parse(file.read_text())
    tests['python_syntax']=True
    result=dict(tests=tests,passed=all(tests.values()),scope='Offline contracts only; no Lyrical runtime or MPPI tuning',synthetic_angle_fixture_not_a_robot_measurement=True)
    (ROOT/'simulation/coppeliasim/reports/contracts.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));assert result['passed']


if __name__=='__main__':main()
