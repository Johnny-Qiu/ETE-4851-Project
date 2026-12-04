"""Live Lyrical + Nav2 + native CoppeliaSim acceptance, localhost domain only.

Truth localization is explicit for controller isolation. This is not EKF or
hardware validation. Logs stay in the new distro; JSON summaries are exportable.
"""
from pathlib import Path
import argparse
import json
import math
import os
import signal
import socket
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry,Path as RosPath
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Imu,LaserScan,Image
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from nav2_msgs.action import NavigateToPose
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from robot_navigation.events import exterior_gap,corners
from robot_description.geometry import load_geometry,turning_radius
from robot_navigation.parameters import render

ROOT=Path(__file__).resolve().parents[3]


def windows_path(path):
    """Path of a repo file as the CoppeliaSim host sees it.

    WSL: /mnt/c/... -> C:/... (unchanged default). Other hosts (e.g. macOS CoppeliaSim with ROS in a Linux VM):
    set AGV_SIM_HOST_REPO to the repo root as the simulator host sees it, and repo paths are remapped onto it.
    """
    value=str(path.resolve())
    host_repo=os.environ.get('AGV_SIM_HOST_REPO')
    if host_repo:
        try:relative=Path(value).relative_to(ROOT)
        except ValueError:return value
        return host_repo.rstrip('/')+'/'+relative.as_posix()
    if value.startswith('/mnt/') and len(value)>7:return value[5].upper()+':'+value[6:]
    return value


class Monitor(Node):
    def __init__(self):
        super().__init__('agv_live_acceptance',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.pose=None;self.velocity=0.;self.sim_time=0.;self.samples=[];self.commands=[];self.counts={};self.stamps={};self.arrivals={};self.path=[];self.plans=[];self.tracking_errors=[]
        self.create_subscription(Odometry,'/odometry/filtered',self.odom,10)
        self.create_subscription(TwistStamped,'/cmd_vel',self.cmd,10)
        self.create_subscription(Clock,'/clock',lambda m:setattr(self,'sim_time',m.clock.sec+m.clock.nanosec*1e-9),10)
        self.create_subscription(RosPath,'/plan',self.plan,10)
        for key,topic,typ in [('wheel','/wheel/odometry',Odometry),('imu','/imu/data',Imu),('scan','/scan',LaserScan),('front','/camera_wide/front/image_raw',Image),('rear','/camera_wide/rear/image_raw',Image)]:
            self.create_subscription(typ,topic,lambda m,k=key:self.count(k,m),qos_profile_sensor_data)
        self.publisher=self.create_publisher(TwistStamped,'/cmd_vel',10)
        self.action=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.states={name:self.create_client(GetState,'/'+name+'/get_state') for name in ('map_server','controller_server','planner_server','behavior_server','bt_navigator')}
        self.parameters=self.create_client(GetParameters,'/controller_server/get_parameters')
        self.collision_sampler=None;self.collisions=0;self.minimum_clearance=math.inf
        self.contact_messages=0;self.contact_wall=-math.inf
        self.create_subscription(String,'/simulation/contacts',self.contacts,10)

    def contacts(self,msg):
        self.collisions=max(self.collisions,json.loads(msg.data)['collision_steps'])
        self.contact_messages+=1;self.contact_wall=time.monotonic()

    def plan(self,msg):
        poses=[]
        for stamped in msg.poses:
            p=stamped.pose.position;q=stamped.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            poses.append((p.x,p.y,yaw))
        self.plans.append(dict(t=self.sim_time,poses=poses));self.path=[p[:2] for p in poses]

    def count(self,key,msg):
        self.counts[key]=self.counts.get(key,0)+1
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.stamps.setdefault(key,[]).append(stamp)
        self.arrivals.setdefault(key,[]).append(time.monotonic())

    def odom(self,msg):
        q=msg.pose.pose.orientation;p=msg.pose.pose.position
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.pose=(p.x,p.y,yaw);self.velocity=msg.twist.twist.linear.x
        self.samples.append(dict(t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,wall=time.monotonic(),x=p.x,y=p.y,yaw=yaw,v=self.velocity,w=msg.twist.twist.angular.z))
        if len(self.path)>1:
            distances=[]
            for a,b in zip(self.path,self.path[1:]):
                dx,dy=b[0]-a[0],b[1]-a[1];den=dx*dx+dy*dy
                fraction=max(0,min(1,((p.x-a[0])*dx+(p.y-a[1])*dy)/den)) if den else 0
                distances.append(math.hypot(p.x-a[0]-fraction*dx,p.y-a[1]-fraction*dy))
            self.tracking_errors.append(min(distances))
        if self.collision_sampler:
            hit,clearance=self.collision_sampler(self.pose)
            self.collisions+=int(hit);self.minimum_clearance=min(self.minimum_clearance,clearance)

    def cmd(self,msg):
        self.commands.append(dict(wall=time.monotonic(),t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,v=msg.twist.linear.x,w=msg.twist.angular.z))

    def spin(self,seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:rclpy.spin_once(self,timeout_sec=min(.01,max(0,deadline-time.monotonic())))

    def wait(self,predicate,seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            if predicate():return True
            self.spin(.02)
        return bool(predicate())

    def ready(self,seconds=45,process=None):
        requests={}
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            if process is not None and process.poll() is not None:raise RuntimeError('Nav2 launch exited before activation')
            for name,client in self.states.items():
                future=requests.get(name)
                if future is None and client.service_is_ready():requests[name]=client.call_async(GetState.Request())
                elif future is not None and future.done() and future.result().current_state.id!=3:requests[name]=None
            if self.pose and all(f and f.done() and f.result().current_state.id==3 for f in requests.values()) and len(requests)==len(self.states):return True
            self.spin(.1)
        return False

    def velocity_for(self,v,w,seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            msg=TwistStamped();msg.header.frame_id='base_link';msg.header.stamp=self.get_clock().now().to_msg()
            msg.twist.linear.x=float(v);msg.twist.angular.z=float(w);self.publisher.publish(msg);self.spin(.04)

    def parameter_readback(self,extra=()):
        names=['FollowPath.'+k for k in ('vx_max','vx_min','model_dt','time_steps','batch_size','vx_std','wz_std','az_max','gamma','ackermann.min_turning_r','PathAlignCritic.cost_weight','PathFollowCritic.offset_from_furthest')]
        names+=['PathHandler.prune_distance']+['goal_checker.'+k for k in ('plugin','stateful','xy_goal_tolerance','yaw_goal_tolerance','trans_stopped_velocity','rot_stopped_velocity')]
        names+=list(extra)
        if not self.wait(self.parameters.service_is_ready,5):raise RuntimeError('Controller parameter service unavailable')
        request=GetParameters.Request();request.names=names;future=self.parameters.call_async(request)
        if not self.wait(future.done,5):raise RuntimeError('Controller parameter readback timed out')
        fields={1:'bool_value',2:'integer_value',3:'double_value',4:'string_value',9:'string_array_value'}
        return {name:getattr(value,fields[value.type]) if value.type in fields else None for name,value in zip(names,future.result().values)}

    def goal(self,pose,timeout=40):
        self.path=[];self.plans=[];self.tracking_errors=[];began=self.sim_time
        if not self.wait(lambda:self.action.server_is_ready(),10):return dict(success=False,error='action server unavailable')
        goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=self.get_clock().now().to_msg()
        goal.pose.pose.position.x=float(pose[0]);goal.pose.pose.position.y=float(pose[1]);goal.pose.pose.orientation.z=math.sin(pose[2]/2);goal.pose.pose.orientation.w=math.cos(pose[2]/2)
        future=self.action.send_goal_async(goal)
        if not self.wait(future.done,10) or not future.result().accepted:return dict(success=False,error='goal rejected')
        handle=future.result();result=handle.get_result_async()
        done=self.wait(result.done,timeout)
        if not done:
            cancel=handle.cancel_goal_async();self.wait(cancel.done,3)
        error=math.dist(self.pose[:2],pose[:2]) if self.pose else math.inf
        yaw_error=abs(math.atan2(math.sin(self.pose[2]-pose[2]),math.cos(self.pose[2]-pose[2]))) if self.pose else math.inf
        errors=sorted(self.tracking_errors)
        return dict(success=bool(done and result.result().status==4),status=result.result().status if done else 'timeout',target_pose=pose,action_completion_pose=self.pose,action_error_distance_m=error,action_yaw_error_rad=yaw_error,action_speed_mps=self.velocity,completion_sim_s=self.sim_time-began,path_error_p95_m=errors[min(len(errors)-1,int(.95*len(errors)))] if errors else None)


def main():
    p=argparse.ArgumentParser();p.add_argument('--surface',choices=['grass','pavement'],default='grass');p.add_argument('--case',choices=['probe','straight','reverse','offset','circle','coast','obstacle','dock'],default='probe')
    p.add_argument('--drift',type=float,default=19.);p.add_argument('--camera-hz',type=float,default=30.);p.add_argument('--output',required=True);p.add_argument('--port',type=int,default=23010);p.add_argument('--sim-host',default='127.0.0.1');p.add_argument('--tuning-file',default='')
    p.add_argument('--simulation-step',type=float,choices=[.01,.02],default=.02)
    p.add_argument('--native-pacer',action='store_true')
    args=p.parse_args()
    if os.environ.get('WSL_DISTRO_NAME')!='AGV-Lyrical' or os.environ.get('ROS_DISTRO')!='lyrical':raise RuntimeError('New AGV-Lyrical environment required')
    output=Path(args.output);output.mkdir(parents=True,exist_ok=True)
    geometry=load_geometry(ROOT/'johnny/config/robot_geometry.json')
    maximum=geometry['drive_calibration'][args.surface]['throttle_speed_mps'][-1][1]
    minimum_radius=turning_radius(geometry)
    with socket.create_connection((args.sim_host,args.port),timeout=5):pass
    client=RemoteAPIClient(host=args.sim_host,port=args.port);client.timeout=10
    s=client.require('sim')
    if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Dedicated simulator must be stopped')
    s.loadScene(windows_path(ROOT/'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'))
    s.setFloatParam(s.floatparam_simulation_time_step,args.simulation_step)
    body=s.getObject('/AGV');cfg=s.unpackTable(s.readCustomDataBlock(body,'LYRICAL_CONFIG'))
    cfg['simulationOnly']['simulationTimeStep']=args.simulation_step
    s.writeCustomDataBlock(body,'LYRICAL_CONFIG',s.packTable(cfg))
    obstacle=None
    if args.case=='obstacle':
        obstacle=s.createPrimitiveShape(s.primitiveshape_cuboid,[.6,.6,.3],0);s.setObjectPosition(obstacle,-1,[4.5,0,.15]);s.setObjectInt32Param(obstacle,s.shapeintparam_static,1);s.setObjectInt32Param(obstacle,s.shapeintparam_respondable,1);s.setObjectAlias(obstacle,'AcceptanceObstacle')
    children=[];logs=[]
    def launch(arguments,name):
        file=(output/(name+'.log')).open('w');logs.append(file)
        process=subprocess.Popen(arguments,stdout=file,stderr=subprocess.STDOUT,start_new_session=True);children.append(process);return process
    rclpy.init();monitor=Monitor();result=dict(surface=args.surface,case=args.case,native_pacer=args.native_pacer,simulation_step_s=args.simulation_step,truth_localization=True,steering_center_to_lock_s=geometry['steering_center_to_lock_s'],imu_heading_mode='gyro_only',success=False)
    if obstacle is not None:
        cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
        params=render((ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml').read_text(),geometry,cad,args.surface)
        footprint=json.loads(params['local_costmap']['local_costmap']['ros__parameters']['footprint'])
        length=2*max(abs(p[0]) for p in footprint);width=2*max(abs(p[1]) for p in footprint)
        def collision(pose):
            clearance=exterior_gap(corners(pose,length,width),corners((4.5,0,0),.6,.6))
            return False,clearance
        monitor.collision_sampler=collision
    try:
        launch(['ros2','launch','robot_navigation','sim.launch.py',f'geometry_file:={ROOT}/johnny/config/robot_geometry.json',f'lidar_mount_file:={ROOT}/johnny/config/lidar_mount.json',f'sim_port:={args.port}',f'sim_host:={args.sim_host}',f'native_pacer:={str(args.native_pacer).lower()}','truth_localization:=true',f'camera_hz:={args.camera_hz}',f'surface:={args.surface}',f'drift_deg_per_5m:={args.drift}','imu_heading_mode:=gyro_only'],'bridge')
        if not monitor.wait(lambda:monitor.pose is not None,25):raise RuntimeError('No truth odometry; inspect bridge.log')
        result['actual_simulation_step_s']=s.getFloatParam(s.floatparam_simulation_time_step)
        result['newton_dynamics_step_s']=s.getFloatProperty(s.handle_scene,'dynamicsStepSize')
        if abs(result['actual_simulation_step_s']-args.simulation_step)>1e-8:raise RuntimeError('Scene reset the requested simulation callback interval')
        nav_arguments=['ros2','launch','robot_navigation','nav2_initial.launch.py',f'geometry_file:={ROOT}/johnny/config/robot_geometry.json',f'map_file:={ROOT}/simulation/coppeliasim/maps/events34.yaml',f'surface:={args.surface}']
        # An empty harness argument explicitly selects the historical baseline;
        # the user-facing launch now defaults to the validated simulation profile.
        nav_arguments.append(f'tuning_file:={args.tuning_file}')
        nav=launch(nav_arguments,'nav2')
        if not monitor.ready(process=nav):raise RuntimeError('Nav2 did not activate; inspect nav2.log')
        result['controller_parameters']=monitor.parameter_readback()
        if abs(result['controller_parameters']['FollowPath.vx_max']-maximum)>1e-6 or abs(result['controller_parameters']['FollowPath.ackermann.min_turning_r']-minimum_radius)>1e-6:raise RuntimeError('Activated controller does not match measured speed/radius')
        wall=time.monotonic();sim=monitor.sim_time
        if args.case=='probe':monitor.spin(10);result['success']=True
        elif args.case in ('straight','obstacle','reverse','offset'):
            target={'straight':(7.,0.,0.),'obstacle':(10.,0.,0.),'reverse':(-3.,0.,0.),'offset':(3.,3.,math.pi/2)}[args.case]
            result.update(monitor.goal(target))
        elif args.case=='dock':
            post=json.loads((ROOT/'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())[0]
            result.update(monitor.goal(post['staging'],60))
        elif args.case=='circle':
            start=len(monitor.samples);monitor.velocity_for(.4,.4/minimum_radius,5)
            rows=monitor.samples[start+30:];radii=[abs(r['v']/r['w']) for r in rows if abs(r['w'])>.1]
            radius=sum(radii)/len(radii) if radii else None
            result.update(radius_m=radius,success=radius is not None and abs(radius-minimum_radius)<.035)
        elif args.case=='coast':
            monitor.velocity_for(maximum,0,3)
            begin=monitor.pose;released=monitor.sim_time;start=len(monitor.samples)
            monitor.velocity_for(0,0,1.3)
            state=s.unpackTable(s.readCustomDataBlock(body,'SIM_STATE'))
            release_time=state['coastStartTime'];release_pose=state['coastStartPose']
            if not released-.1<=release_time<=released+.3 or len(release_pose)<2:raise RuntimeError('No matching actuator-release event')
            rows=monitor.samples[start:];stopped=next((r['t']-release_time for r in rows if r['t']>=release_time and abs(r['v'])<.005),None)
            coast=math.dist(release_pose[:2],monitor.pose[:2]);expected=geometry['drive_calibration'][args.surface]
            result.update(coast_distance_m=coast,coast_time_s=stopped,command_to_stop_distance_m=math.dist(begin[:2],monitor.pose[:2]),actuator_release_latency_s=release_time-released,
                          actuator_release_time_s=release_time,actuator_release_speed_mps=state['coastStartSpeed'],
                          success=abs(coast-expected['coast_stop_distance_m'])<.06 and stopped is not None and abs(stopped-expected['coast_stop_time_s'])<.12)
        result['real_time_factor']=(monitor.sim_time-sim)/(time.monotonic()-wall)
        monitor.velocity_for(0,0,.8)
        if 'target_pose' in result:
            target=result['target_pose'];pose=monitor.pose
            error=math.dist(pose[:2],target[:2]);yaw_error=abs(math.atan2(math.sin(pose[2]-target[2]),math.cos(pose[2]-target[2])))
            last=monitor.samples[-1]
            result.update(pose=pose,error_distance_m=error,yaw_error_rad=yaw_error,resting_speed_mps=abs(last['v']),resting_yaw_rate_rps=abs(last['w']),settle_wall_s=.8)
            result['success']=result['success'] and error<.12 and yaw_error<.12 and abs(last['v'])<.02 and abs(last['w'])<.05
        result['peak_speed_mps']=max((abs(r['v']) for r in monitor.samples),default=0)
        result['peak_forward_speed_mps']=max((r['v'] for r in monitor.samples),default=0)
        result['peak_reverse_speed_mps']=max((-r['v'] for r in monitor.samples),default=0)
        if monitor.plans and len(monitor.plans[0]['poses'])>1:
            plan=monitor.plans[0]['poses'];a,b=plan[:2]
            result['initial_plan_starts_reverse']=(b[0]-a[0])*math.cos(a[2])+(b[1]-a[1])*math.sin(a[2])<0
            result['initial_plan_length_m']=sum(math.dist(a[:2],b[:2]) for a,b in zip(plan,plan[1:]))
        if args.case=='reverse':result['success']=result['success'] and result.get('initial_plan_starts_reverse',False) and result['peak_reverse_speed_mps']>.3
        result['collision_samples']=monitor.collisions
        result['collision_scope']='respondable robot vs other respondable shapes excluding FlatGrass; every simulation callback'
        result['contact_messages']=monitor.contact_messages
        result['success']=result['success'] and monitor.collisions==0 and monitor.contact_messages>0 and time.monotonic()-monitor.contact_wall<.3
        if obstacle is not None:
            result['minimum_clearance_m']=monitor.minimum_clearance
            result['full_speed_reached']=result['peak_speed_mps']>=.9*maximum
            result['success']=result['success'] and monitor.collisions==0 and result['full_speed_reached']
        result['sensor_hz']={key:(len(stamps)-1)/(max(stamps)-min(stamps)) if len(stamps)>1 and max(stamps)>min(stamps) else 0 for key,stamps in monitor.stamps.items()}
        result['samples']=len(monitor.samples);result['command_count']=len(monitor.commands)
        gaps=sorted(b['wall']-a['wall'] for a,b in zip(monitor.commands,monitor.commands[1:]))
        result['command_gap_p95_wall_s']=gaps[min(len(gaps)-1,int(.95*len(gaps)))] if gaps else None
    except Exception as exc:
        result['error']=str(exc)
    finally:
        for child in reversed(children):
            if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
        for child in reversed(children):
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        for file in logs:file.close()
        nav_log=output/'nav2.log'
        if nav_log.exists():result['controller_deadline_warnings']=nav_log.read_text(errors='replace').count('Control loop missed its desired rate')
        if s.getSimulationState()!=s.simulation_stopped:
            s.stopSimulation();s.setStepping(False)
        monitor.destroy_node();rclpy.shutdown()
        if monitor.samples:
            first,last=monitor.samples[0],monitor.samples[-1]
            if last['wall']>first['wall']:result['overall_real_time_factor']=(last['t']-first['t'])/(last['wall']-first['wall'])
        result.setdefault('sensor_hz',{key:(len(stamps)-1)/(max(stamps)-min(stamps)) if len(stamps)>1 and max(stamps)>min(stamps) else 0 for key,stamps in monitor.stamps.items()})
        arrival_gaps={key:sorted(b-a for a,b in zip(values,values[1:])) for key,values in monitor.arrivals.items()}
        result['arrival_gap_p95_wall_s']={key:values[min(len(values)-1,int(.95*len(values)))] if values else None for key,values in arrival_gaps.items()}
        targets=dict(wheel=geometry['telemetry_rate_hz'],imu=geometry['telemetry_rate_hz'],scan=geometry['lidar_rate_hz'],front=args.camera_hz,rear=args.camera_hz)
        result['timing_passed']=all(abs(result['sensor_hz'].get(k,0)-v)<=max(.5,.05*v) for k,v in targets.items()) and .95<=result.get('real_time_factor',0)<=1.05
        limits=dict(wheel=.08,imu=.08,scan=.15,front=.07,rear=.07)
        result['delivery_passed']=all(result['arrival_gap_p95_wall_s'].get(k) is not None and result['arrival_gap_p95_wall_s'][k]<=limit for k,limit in limits.items())
        if len(monitor.commands)>100:result['delivery_passed']=result['delivery_passed'] and result.get('command_gap_p95_wall_s',math.inf)<=.08
        result['success']=result['success'] and result['timing_passed'] and result['delivery_passed']
        (output/'trace.json').write_text(json.dumps(dict(samples=monitor.samples,commands=monitor.commands,plans=monitor.plans)))
        (output/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    if not result['success']:raise SystemExit(1)


if __name__=='__main__':main()
