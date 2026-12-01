"""Pi-only bounded checks. Never loads hardware, activates controllers or sends goals."""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import yaml
from .nav2_schema_152 import SCHEMA, SOURCES
from robot_description.geometry import load_geometry, turning_radius, UnmeasuredGeometry
from .parameters import render
from .bt_defaults import NAVIGATION_NODES, default_replanning_tree

PACKAGES = ('nav2_bringup','nav2_mppi_controller','nav2_controller','nav2_costmap_2d',
            'nav2_smac_planner','nav2_planner','nav2_map_server','nav2_bt_navigator','nav2_behaviors')
PLACEHOLDERS = {
 ('controller_server','FollowPath.ackermann.min_turning_r'):'UNMEASURED_LOCK_RADIUS_M',
 ('planner_server','GridBased.minimum_turning_radius'):'UNMEASURED_LOCK_RADIUS_M',
 ('controller_server','FollowPath.vx_max'):'GEOMETRY_TOP_SPEED_MPS',
 ('local_costmap/local_costmap','footprint'):'CAD_GENERATED_FOOTPRINT',
 ('global_costmap/global_costmap','footprint'):'CAD_GENERATED_FOOTPRINT',
}

class UniqueLoader(yaml.SafeLoader):
    pass

def unique_mapping(loader, node, deep=False):
    out = {}
    for key_node, value_node in node.value:
        key=loader.construct_object(key_node, deep=deep)
        if key in out: raise ValueError('Duplicate YAML key: '+str(key))
        out[key]=loader.construct_object(value_node, deep=deep)
    return out
UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, unique_mapping)

def flatten(data, prefix=''):
    for key,value in data.items():
        name=prefix+str(key)
        if isinstance(value,dict): yield from flatten(value,name+'.')
        else: yield name,value

def nodes(data, prefix=''):
    if not isinstance(data,dict): raise ValueError('YAML node must be a mapping')
    for name,value in data.items():
        if not isinstance(value,dict): raise ValueError('Expected node namespace: '+str(name))
        path=prefix+name
        if 'ros__parameters' in value:
            if set(value)!={'ros__parameters'}: raise ValueError('Mixed ROS parameters/namespaces at '+path)
            yield path,value['ros__parameters']
        else: yield from nodes(value,path+'/')

def valid_type(value, kind):
    return {'bool': lambda:type(value) is bool,
            'int': lambda:type(value) is int,
            'float': lambda:type(value) is float and math.isfinite(value),
            'str': lambda:isinstance(value,str),
            'strings':lambda:isinstance(value,list) and all(isinstance(v,str) for v in value)}[kind]()

def audit_document(data, file=''):
    report=[]
    for node,parameters in nodes(data):
        for name,value in flatten(parameters):
            spec=SCHEMA.get(node,{}).get(name)
            deferred=isinstance(value,str) and PLACEHOLDERS.get((node,name))==value
            passed=bool(spec and (deferred or valid_type(value,spec[0])))
            if passed and name=='FollowPath.PathAngleCritic.mode': passed=value in (0,1,2)
            report.append(dict(file=file,node=node,parameter=name,value=value,
                passed=passed,validation='deferred geometry value; name/type target checked' if deferred else '1.5.2 declaration subset',
                expected_type=spec[0] if spec else 'UNKNOWN: review declaration before adding',
                source=SOURCES[spec[1]] if spec else None))
    if not report: raise ValueError('No ROS parameters in '+file)
    return report

def installed_versions():
    from ament_index_python.packages import get_package_share_directory
    for package in PACKAGES:
        share=Path(get_package_share_directory(package))
        version=ET.parse(share/'package.xml').getroot().findtext('version')
        print(package+'='+str(version)+' '+str(share),flush=True)
        if version!='1.5.2': raise ValueError(package+' must be 1.5.2 for this checked schema')
    p=subprocess.run(['dpkg-query','-W','-f=${Package}\t${Version}\n',
        'ros-lyrical-nav2-bringup','ros-lyrical-nav2-mppi-controller'],text=True,capture_output=True,timeout=10)
    print(p.stdout, end=''); print(p.stderr,end='')
    if p.returncode: raise RuntimeError('dpkg package version lookup failed')

def installed_plugins():
    from ament_index_python.packages import get_package_share_directory
    classes=set()
    for package in PACKAGES:
        for file in Path(get_package_share_directory(package)).rglob('*.xml'):
            try: tree=ET.parse(file)
            except ET.ParseError: continue
            for cls in tree.iter('class'):
                classes.update(v for v in (cls.get('name'),cls.get('type')) if v)
    return classes

def check_plugins(data, classes):
    required=set()
    for node,parameters in nodes(data):
        for key,value in flatten(parameters):
            if key.endswith('.plugin'): required.add(value)
            if key=='FollowPath.critics':
                required.update('mppi::critics::'+critic for critic in value)
    for cls in sorted(required):
        passed=cls in classes
        print(('PASS' if passed else 'FAIL')+' installed plugin '+str(cls))
        if not passed: raise ValueError('Plugin not exported by installed packages: '+str(cls))

def guarded_parameters(data, geometry, cad):
    """Runtime-only inactive launch. No invented radius or modified shared JSON."""
    try:
        resolved=render(yaml.safe_dump(data),geometry,cad)
        gate='measurement present; smoke test still keeps all nodes unconfigured'
    except UnmeasuredGeometry:
        resolved=copy.deepcopy(data)
        controller=resolved['controller_server']['ros__parameters']['FollowPath']
        # Remove only unresolved fields in the PRIVATE inactive smoke file.
        # The production renderer and launch still reject the missing lock.
        del controller['ackermann']['min_turning_r']
        del resolved['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius']
        controller['vx_max']=geometry['top_speed_mps_measured']
        for name in ('local_costmap','global_costmap'):
            del resolved[name][name]['ros__parameters']['footprint']
        gate='UNMEASURED_LOCK_ANGLE: MPPI/planner deliberately NOT configured'
    for _,parameters in nodes(resolved): parameters['use_sim_time']=False
    return resolved,gate

def prepare(args):
    geometry=load_geometry(args.geometry);cad=json.loads(Path(args.cad).read_text())
    output=Path(args.output);output.mkdir(parents=True,exist_ok=True)
    documents=[];report=[]
    for file in sorted(Path(args.config_dir).rglob('*.yaml')):
        data=yaml.load(file.read_text(),Loader=UniqueLoader)
        rows=audit_document(data,file.name);report.extend(rows);documents.append((file,data))
    if not documents: raise ValueError('No Nav2 YAML files found')
    for row in report:
        print(('PASS' if row['passed'] else 'FAIL')+' '+row['file']+':'+row['node']+'.'+row['parameter']+' '+row['expected_type'])
    (output/'parameter-audit.json').write_text(json.dumps(report,indent=2))
    if not all(r['passed'] for r in report): raise ValueError('Unknown names or wrong YAML types; see parameter-audit.json')
    if not args.offline:
        installed_versions()
        classes=installed_plugins()
        for _,data in documents:check_plugins(data,classes)
        from ament_index_python.packages import get_package_share_directory
        print('PASS installed default BT 1 Hz planning branch: '+default_replanning_tree(get_package_share_directory('nav2_bt_navigator')))
    else: print('NOT RUN: installed version/plugin checks (offline self-test)')
    primary=next(data for file,data in documents if file.name=='nav2_initial.yaml')
    resolved,gate=guarded_parameters(primary,geometry,cad)
    print('PASS production steering gate: '+gate)
    (output/'guard.json').write_text(json.dumps(dict(gate=gate,controllers_activated=False,geometry_file=str(Path(args.geometry).resolve())),indent=2))
    # Tiny free map is a headless startup fixture, not the competition map.
    (output/'smoke.pgm').write_bytes(b'P5\n20 20\n255\n'+bytes([254])*400)
    (output/'smoke-map.yaml').write_text(yaml.safe_dump(dict(image='smoke.pgm',resolution=.1,origin=[-1.,-1.,0.],negate=0,occupied_thresh=.65,free_thresh=.196)))
    resolved['map_server']['ros__parameters']['yaml_filename']=str(output/'smoke-map.yaml')
    (output/'inactive-params.yaml').write_text(yaml.safe_dump(resolved,sort_keys=False))

def runtime(args):
    import rclpy
    from lifecycle_msgs.srv import GetState
    from rcl_interfaces.srv import ListParameters,DescribeParameters
    output=Path(args.output).resolve()
    namespace='pi_smoke_'+str(os.getpid())
    (output/'namespaced-params.yaml').write_text(yaml.safe_dump({namespace:yaml.safe_load((output/'inactive-params.yaml').read_text())}))
    log=(output/'nav2-headless.log').open('w')
    command=['ros2','launch','robot_navigation','pi_smoke.launch.py',
             'params_file:='+str(output/'namespaced-params.yaml'),'namespace:='+namespace]
    child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();probe=rclpy.create_node('pi_smoke_probe',namespace='/'+namespace)
    targets=[name for name,_ in NAVIGATION_NODES];seen=set();last_seen={};checks=[];started=time.monotonic()
    try:
        clients={name:probe.create_client(GetState,'/'+namespace+'/'+name+'/get_state') for name in targets}
        def request(client,req,seconds=1.):
            future=client.call_async(req);rclpy.spin_until_future_complete(probe,future,timeout_sec=seconds)
            if not future.done():future.cancel();return None
            return future.result()
        while time.monotonic()-started<args.seconds:
            if child.poll() is not None:raise RuntimeError('Nav2 launch exited early; see nav2-headless.log')
            for name,client in clients.items():
                if not client.service_is_ready():continue
                response=request(client,GetState.Request())
                if response is None:continue
                if response.current_state.id!=1:raise RuntimeError(name+' left UNCONFIGURED state; refusing activation')
                seen.add(name);last_seen[name]=time.monotonic()
            rclpy.spin_once(probe,timeout_sec=.1)
            time.sleep(.1)
        if seen!=set(targets):raise RuntimeError('Missing lifecycle nodes: '+str(set(targets)-seen))
        if any(time.monotonic()-last_seen[name]>3 for name in targets):raise RuntimeError('A Nav2 node disappeared during the smoke window')
        # Read back declarations where available. Absence is DEFERRED, not a fake
        # acceptance: inactive plugins have not declared/consumed all overrides.
        audit=json.loads((output/'parameter-audit.json').read_text())
        for name in targets:
            client=probe.create_client(DescribeParameters,'/'+namespace+'/'+name+'/describe_parameters')
            rows=[r for r in audit if r['node']==name]
            req=DescribeParameters.Request();req.names=[r['parameter'] for r in rows]
            response=request(client,req,2.)
            if response is None:raise RuntimeError('Parameter service missing: '+name)
            for row,descriptor in zip(rows,response.descriptors):
                checks.append(dict(node=name,parameter=row['parameter'],runtime_type=descriptor.type,
                    status='DECLARED (readback only)' if descriptor.type else 'DEFERRED: plugin remains gated',
                    source_schema_passed=row['passed']))
        (output/'runtime-parameters.json').write_text(json.dumps(checks,indent=2))
        for name in targets:
            for topic,types in probe.get_publisher_names_and_types_by_node(name,'/'+namespace):
                if any(t in ('geometry_msgs/msg/Twist','geometry_msgs/msg/TwistStamped') for t in types):
                    raise RuntimeError('Unexpected velocity publisher in inactive smoke nodes: '+topic)
        print('PASS headless '+str(args.seconds)+'s: all '+str(len(targets))+' Nav2 nodes reachable and UNCONFIGURED; no velocity publishers')
        print('DEFERRED: configure/activate/MPPI compute and plugin declaration readback until measured steering lock; source audit is separate')
    finally:
        probe.destroy_node();rclpy.shutdown()
        if child.poll() is None:
            os.killpg(child.pid,signal.SIGINT)
            try:child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGTERM)
                try:child.wait(timeout=3)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=2)
        log.close()

def main():
    parser=argparse.ArgumentParser()
    sub=parser.add_subparsers(dest='mode',required=True)
    sub.add_parser('versions')
    p=sub.add_parser('audit')
    for key in ('config-dir','geometry','cad','output'):p.add_argument('--'+key,required=True)
    p.add_argument('--offline',action='store_true',help='Only for local tests; Pi wrapper never enables this')
    p=sub.add_parser('runtime');p.add_argument('--output',required=True);p.add_argument('--seconds',type=float,default=20.)
    args=parser.parse_args()
    try:
        if args.mode=='versions':installed_versions()
        elif args.mode=='audit':prepare(args)
        else:runtime(args)
    except Exception as exc:parser.exit(1,'FAIL '+str(exc)+'\n')

if __name__=='__main__':main()