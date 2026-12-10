"""Linux ROS 2 Lyrical bridge, matching INTERFACES.md. No hardware writes.

Default: raw sensors only, using the real-car EKF externally. Explicit truth mode
is available solely for scene/TF bringup and must not run beside an EKF.
"""
import json
import math
import os
import socket
import time
import signal
import io
import queue
import threading
import uuid
from pathlib import Path
from PIL import Image as PilImage
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock as RosClock, ClockType
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped,TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan,Image,CameraInfo,Imu,JointState
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from .bridge_math import image_bgr,finite_command,ranges_front_only,command_is_fresh,relative_imu_quaternion,referee_state,world_to_body,reflex_mount,reflex_limit,reflex_status,drive_model_command
from robot_description.geometry import sha256,load_mount
from robot_description.camera_geometry import calibrate_simulator_image
from .calibration import steps_due,profile
from .race_geometry import lane_from_truth


class Bridge(Node):
    def __init__(self):
        super().__init__('coppelia_bridge')
        for name,value in [('sim_host','127.0.0.1'),('sim_port',23000),('native_pacer',False),('truth_localization',False),('race_lane_truth',False),('camera_hz',30.),('surface','grass'),('steering_center_to_lock_s',0.),('drift_deg_per_5m',19.),('imu_heading_mode','gyro_only'),('geometry_file',''),('lidar_mount_file',''),('calibration_file',''),('safety_reflex',False),('safety_creep_mps',0.),('drive_model_speed',False),('drive_setup_file',''),('allow_crab',False)]:self.declare_parameter(name,value)
        host=self.get_parameter('sim_host').value;port=self.get_parameter('sim_port').value
        with socket.create_connection((host,port),timeout=5):pass
        self.client=RemoteAPIClient(host=host,port=port);self.client.timeout=10
        self.sim=self.client.require('sim');s=self.sim
        if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Load and stop AGV_Events34_Lyrical.ttt before launching')
        self.body=s.getObject('/AGV');self.cfg=self.read('LYRICAL_CONFIG')
        if not self.cfg:raise RuntimeError('Legacy scene: rebuild the geometry-driven Lyrical scene')
        if self.get_parameter('race_lane_truth').value and not self.cfg.get('race'):raise RuntimeError('Load a built race-course scene before enabling ground-truth lane output')
        for key,tag in [('geometry_file','source_geometry_sha256'),('lidar_mount_file','source_lidar_sha256')]:
            if sha256(self.get_parameter(key).value)!=self.cfg[tag]:raise RuntimeError(key+' differs from the built scene; rebuild before launching')
        mount=load_mount(self.get_parameter('lidar_mount_file').value,self.get_parameter('calibration_file').value)
        if abs(mount['resolved_yaw_rad']-self.cfg['lidar']['resolved_yaw_rad'])>1e-8:raise RuntimeError('Scene and target LiDAR yaw calibration differ; rebuild with --calibration')
        self.cfg['plant']=profile(self.cfg['geometry'],self.get_parameter('surface').value,
                                  self.get_parameter('steering_center_to_lock_s').value,
                                  self.get_parameter('drift_deg_per_5m').value)
        self.write('LYRICAL_CONFIG',self.cfg)
        # Optional base_node LiDAR safety reflex (2026-12-09, E4N traffic): the car's base_node clips /cmd_vel with
        # robot_hardware.safety.SafetyReflex (front corridor stop + Event 4 creep); the sim has no base_node, so
        # without this the native harness drives into robots the car would stop for. Same class, same thresholds.
        self.reflex=None;self.safety_stop=False;self.safety_limited=None
        if self.get_parameter('safety_reflex').value:
            from robot_hardware.safety import SafetyReflex
            self.reflex=SafetyReflex(reflex_mount(mount),self.get_parameter('surface').value,creep_mps=float(self.get_parameter('safety_creep_mps').value))
            self.get_logger().info(f'base_node safety reflex ON (creep {self.reflex.creep_mps:.2f} m/s, surface {self.get_parameter("surface").value})')
        # Optional base_node speed path (E4N realistic clock): /cmd_vel speed -> DriveModel throttle (15 % floor) -> speed.
        self.allow_crab=bool(self.get_parameter('allow_crab').value)   # base_node allow_crab: /cmd_vel linear.y -> same-phase axles
        self.drive_model=None
        if self.get_parameter('drive_model_speed').value:
            from robot_hardware.drive_model import DriveModel
            setup=json.loads(Path(self.get_parameter('drive_setup_file').value).read_text())
            geometry=json.loads(Path(self.get_parameter('geometry_file').value).read_text())
            self.drive_model=DriveModel(geometry,setup,self.get_parameter('surface').value)
            self.get_logger().info(f'base_node drive model speed ON (min throttle {self.drive_model.min_throttle:.2f} = {self.drive_model.speed_for(self.drive_model.min_throttle):.2f} m/s, surface {self.drive_model.surface})')
        self.imu_mode=self.get_parameter('imu_heading_mode').value
        if self.imu_mode not in ('gyro_only','relative','disabled'):raise ValueError('imu_heading_mode must be gyro_only, relative or disabled')
        self.initial_imu_yaw=None;self.base=s.getObject('/AGV/base_link')
        self.sensor_script=s.getObject('/AGV/LyricalSensors')
        self.truth=self.get_parameter('truth_localization').value
        self.pubs={key:self.create_publisher(typ,topic,qos_profile_sensor_data if key in ['scan','imu'] else 10) for key,topic,typ in [
            ('encoders','/simulation/encoders',String),('contacts','/simulation/contacts',String),('clock','/clock',Clock),('wheel','/wheel/odometry',Odometry),('imu','/imu/data',Imu),('scan','/scan',LaserScan),('status','/drive/status',String),('joints','/joint_states',JointState),('race_lane','/race/lane',String)]}
        self.pubs['opponent_state']=self.create_publisher(String,'/simulation/opponent_state',10)
        self.cameras={}
        for name in ('front','rear'):
            topic='/camera_wide/'+name
            self.cameras[name]=(s.getObject('/AGV/base_link/camera_'+name),self.create_publisher(Image,topic+'/image_raw',qos_profile_sensor_data),self.create_publisher(CameraInfo,topic+'/camera_info',qos_profile_sensor_data))
        if self.truth:
            self.pubs['filtered']=self.create_publisher(Odometry,'/odometry/filtered',10);self.tf=TransformBroadcaster(self)
            self.get_logger().warning('TRUTH MODE: ideal /odometry/filtered and map/odom/base TF; do not launch hardware EKF/localization simultaneously')
        self.create_subscription(TwistStamped,'/cmd_vel',self.command,10)
        self.steer_mode='4ws'
        self.create_subscription(String,'/drive/steer_mode',self.steering_mode,10)
        self.last_referee=None
        self.create_subscription(String,'/simulation/referee',self.referee,10)
        self.last_command=None;self.last_scan=-1.;self.last_state=-1.;self.last_image=-1.;self.next_truth=0.;self.last_feedback_time=None;self.encoder_pose=[0.,0.,0.];self.t=0.
        self.write('SENSOR_OPTIONS',dict(cameraHz=self.get_parameter('camera_hz').value,images=True,bridgeStreaming=True,visualize=False,raceLaneTruth=self.get_parameter('race_lane_truth').value))
        self.native_pacer=self.get_parameter('native_pacer').value
        self.native_run_id=uuid.uuid4().hex
        if self.native_pacer:
            self.write('NATIVE_PACER_REQUEST',dict(run_id=self.native_run_id,action='start',wall_created_s=time.time(),geometry_sha256=self.cfg['source_geometry_sha256']))
            deadline=time.monotonic()+10
            while True:
                status=self.read('NATIVE_PACER_STATUS')
                if status and status['run_id']==self.native_run_id:
                    if status['state']=='running':break
                    if status['state']=='error':raise RuntimeError(status['error'])
                if time.monotonic()>deadline:raise RuntimeError('Start native_pacer.py on the CoppeliaSim host before using native_pacer:=true')
                time.sleep(.02)
        else:s.setStepping(True);s.startSimulation()
        # Dedicated server: avoid its default 2 ms polling tail per active client
        # on every physics step. This changes RPC scheduling, not physics time.
        s.setThreadSwitchTiming(.00001)
        # Physics/wall pacing is independent of command and sensor frequencies.
        self.physics_dt=float(s.getFloatParam(s.floatparam_simulation_time_step))
        self.wall_start=time.monotonic();self.last_imu=-1.;self.last_write=-1.;self.sent_vx=0.
        self.profile_times=[0.,0.,0.,0];self.profile_wall=self.wall_start
        self.batches=queue.Queue(maxsize=32);self.worker_error=None;self.worker_stop=threading.Event()
        # Once started, the worker exclusively owns the ZMQ client (including
        # cleanup). Thread.start is the memory barrier for socket migration.
        self.worker=threading.Thread(target=self.run_simulation,name='coppelia_io',daemon=True)
        self.worker.start()
        self.timer=self.create_timer(.005,self.publish_pending,clock=RosClock(clock_type=ClockType.STEADY_TIME))
    def read(self,key):
        raw=self.sim.readCustomDataBlock(self.body,key);return self.sim.unpackTable(raw) if raw else None
    def write(self,key,value):self.sim.writeCustomDataBlock(self.body,key,self.sim.packTable(value))
    def stamp(self,msg,t,frame):
        msg.header.stamp.sec=int(t);msg.header.stamp.nanosec=int(round((t-int(t))*1e9));msg.header.frame_id=frame
        if msg.header.stamp.nanosec>=1000000000:msg.header.stamp.sec+=1;msg.header.stamp.nanosec-=1000000000
    def command(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        v=msg.twist
        if not finite_command(v.linear.x,v.linear.y,v.angular.z):return
        # Header time must use this simulation's /clock. Arrival lease is also bounded.
        if stamp>self.t+.05 or self.t-stamp>.5:return
        self.last_command=(time.monotonic(),stamp,float(v.linear.x),float(v.linear.y),float(v.angular.z))

    def referee(self,msg):
        try:self.last_referee=(time.monotonic(),json.loads(msg.data))
        except (ValueError,TypeError):self.last_referee=None

    def steering_mode(self,msg):
        if msg.data in ('4ws','front','rear'):self.steer_mode=msg.data
        else:self.get_logger().warning('Ignoring unknown steering mode: '+msg.data)
    def run_simulation(self):
        try:
            while not self.worker_stop.is_set():
                self.tick();self.worker_stop.wait(self.physics_dt/2 if self.native_pacer else .0005)
        except Exception as exc:self.worker_error=exc
        finally:
            try:self.stop()
            except Exception as exc:self.worker_error=exc

    def publish_pending(self):
        if self.worker_error:raise RuntimeError('Simulation I/O failed') from self.worker_error
        for _ in range(8):
            try:batch=self.batches.get_nowait()
            except queue.Empty:return
            contacts={key:batch[key] for key in ('time','collision_steps','last_collision_time')}
            if batch.get('contact_samples'):contacts['samples']=batch['contact_samples']
            self.pubs['contacts'].publish(String(data=json.dumps(contacts)))
            for frame in batch['frames']:
                self.publish_frame(frame)
                if 'opponent_state' in frame:
                    self.pubs['opponent_state'].publish(String(data=json.dumps(frame['opponent_state'])))
    def tick(self):
        s=self.sim
        cmd=self.last_command
        if cmd and command_is_fresh(cmd[0],cmd[1],self.t,time.monotonic()):_,_,vx,vy,wz=cmd
        else:vx,vy,wz=0.,0.,0.
        asked=vx;vx,self.safety_stop=reflex_limit(self.reflex,self.t,vx);self.safety_limited=abs(vx) if vx!=asked else None
        vx,vy,wz=drive_model_command(self.drive_model,vx,vy,wz)
        command=None
        if self.t-self.last_write>=1/self.cfg['geometry']['command_rate_hz']-1e-6 or (vx==0 and self.sent_vx!=0):
            command=dict(time=self.t,vx=vx,vy=vy if self.allow_crab else 0.,wz=wz,steer_mode=self.steer_mode,crab=self.allow_crab);self.last_write=self.t;self.sent_vx=vx
        due=1 if self.native_pacer else steps_due(time.monotonic()-self.wall_start,self.t,self.physics_dt,max_steps=1)
        if not due:return
        if command is not None and not self.native_pacer:self.write('TWIST_COMMAND',command)
        begin=time.monotonic()
        if not self.native_pacer:
            for _ in range(due):s.step()
        stepped=time.monotonic()
        referee=referee_state(self.last_referee,self.t,time.monotonic())
        batch=s.callScriptFunction('bridgeExchange',self.sensor_script,command if self.native_pacer else None,referee)
        exchanged=time.monotonic()
        if batch['dropped']:raise RuntimeError('Simulator sensor queue overflow; bridge cannot keep up')
        self.t=float(batch['time'])
        # Clock publication cannot wait behind image conversion/publication in
        # the executor: Nav2's Rate uses /clock for its 25 Hz control loop.
        clock=Clock();clock.clock.sec=int(self.t);clock.clock.nanosec=int((self.t-int(self.t))*1e9);self.pubs['clock'].publish(clock)
        try:self.batches.put_nowait(batch)
        except queue.Full:raise RuntimeError('ROS publishing cannot keep up with simulator sensor stream')
        self.profile_times[0]+=stepped-begin;self.profile_times[1]+=exchanged-stepped;self.profile_times[2]+=time.monotonic()-exchanged;self.profile_times[3]+=len(batch['frames'])
        if time.monotonic()-self.profile_wall>=5:
            self.get_logger().info('Bridge timing steps/exchange/enqueue/count: '+str(self.profile_times))
            self.profile_times=[0.,0.,0.,0];self.profile_wall=time.monotonic()

    def publish_frame(self,frame):
        if frame.get('race_truth'):
            for observation in lane_from_truth(self.cfg['race'],self.cfg['cameraModels'],frame['race_truth'],frame['time']):
                self.pubs['race_lane'].publish(String(data=json.dumps(observation)))
        state=frame.get('state')
        if state and state['time']!=self.last_state:
            dt=0. if self.last_feedback_time is None else state['time']-self.last_feedback_time;self.last_feedback_time=state['time']
            x,y,a=self.encoder_pose;mid=a+state['wheelWz']*dt/2;x+=state['wheelVx']*math.cos(mid)*dt;y+=state['wheelVx']*math.sin(mid)*dt;a+=state['wheelWz']*dt;self.encoder_pose=[x,y,a]
            msg=Odometry();self.stamp(msg,state['time'],'odom');msg.child_frame_id='base_link';msg.pose.pose.position.x=x;msg.pose.pose.position.y=y;msg.pose.pose.orientation.z=math.sin(a/2);msg.pose.pose.orientation.w=math.cos(a/2)
            msg.twist.twist.linear.x=float(state['wheelVx']);msg.twist.twist.linear.y=0.;msg.twist.twist.angular.z=float(state['wheelWz']);self.pubs['wheel'].publish(msg)
            self.pubs['encoders'].publish(String(data=json.dumps({key:state[key] for key in ('time','frontEncoderCounts','rearEncoderCounts','frontEncoderVx','rearEncoderVx','encoderCountsPerMeter')})))
            joints=JointState();self.stamp(joints,state['time'],'base_link');joints.name=state['jointNames'];joints.position=state['jointPositions'];joints.velocity=state['jointVelocities'];self.pubs['joints'].publish(joints)
            data=state['status']
            if self.reflex is not None:   # base_node's drive/status JSON (goal_follower and game_core read it)
                data=reflex_status(data,state['wheelVx'],self.safety_limited,self.safety_stop,self.reflex.clear_distance)
            status=String();status.data=data;self.pubs['status'].publish(status);self.last_state=state['time']
        truth=frame.get('truth')
        if self.truth and truth:
            pose=truth['pose'];v=truth['worldVelocity'];w=truth['worldAngularVelocity'];q=pose[3:];yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
            msg=Odometry();self.stamp(msg,truth['time'],'odom');msg.child_frame_id='base_link';msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=pose[:3];msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w=q
            linear=world_to_body(q,v);angular=world_to_body(q,w)
            msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.linear.z=linear
            msg.twist.twist.angular.x,msg.twist.twist.angular.y,msg.twist.twist.angular.z=angular
            self.pubs['filtered'].publish(msg)
            tf=TransformStamped();tf.header=msg.header;tf.child_frame_id='base_link';tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=pose[:3];tf.transform.rotation=msg.pose.pose.orientation
            identity=TransformStamped();self.stamp(identity,truth['time'],'map');identity.child_frame_id='odom';identity.transform.rotation.w=1.;self.tf.sendTransform([identity,tf])
        scan=frame.get('scan')
        if scan and scan['time']!=self.last_scan:
            msg=LaserScan();self.stamp(msg,scan['time'],'laser');msg.angle_min=float(scan['angleMin']);msg.angle_increment=float(scan['angleIncrement']);msg.angle_max=msg.angle_min+359*msg.angle_increment;msg.range_min=.04;msg.range_max=12.;msg.scan_time=.1
            m=self.cfg['lidar'];msg.ranges=ranges_front_only(scan['ranges'],msg.angle_min,msg.angle_increment,m['resolved_yaw_rad'],m['upside_down']);self.pubs['scan'].publish(msg);self.last_scan=scan['time']
            if self.reflex is not None:self.reflex.update_scan(float(scan['time']),msg.ranges,msg.angle_min,msg.angle_increment,msg.range_min)
        imu=frame.get('imu')
        if imu and imu['time']!=self.last_imu:
            msg=Imu();self.stamp(msg,imu['time'],'imu_link')
            q=imu['quaternion']
            if self.initial_imu_yaw is None:self.initial_imu_yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
            if self.imu_mode=='relative':
                msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w=relative_imu_quaternion(q,self.initial_imu_yaw)
            else:msg.orientation_covariance[0]=-1.
            msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z=imu['angularVelocity']
            if self.imu_mode=='disabled':msg.angular_velocity_covariance[0]=-1.
            msg.linear_acceleration_covariance[0]=-1.;self.pubs['imu'].publish(msg)
            self.last_imu=imu['time']
        images=frame.get('images')
        if images:
            for name,(h,pub,info_pub) in self.cameras.items():
                model=self.cfg['cameraModels'][name]
                native=PilImage.open(io.BytesIO(images[name]['jpeg'])).convert('RGB')
                image=calibrate_simulator_image(native,model);raw=image.tobytes();width,height=image.size;msg=Image();self.stamp(msg,frame['time'],'camera_'+name+'_optical');msg.width=width;msg.height=height;msg.encoding='bgr8';msg.step=width*3
                # ROS's bytes setter validates every pixel in Python. Fill its
                # native uint8 array directly to avoid 41M type checks/second.
                msg.data.frombytes(image_bgr(raw,width,height));pub.publish(msg)
                info=CameraInfo();info.header=msg.header;info.width=width;info.height=height;fx=model.get('focal_x_px',model['focal_length_px']);fy=model.get('focal_y_px',model['focal_length_px']);cx=width/2;cy=height/2;info.distortion_model='plumb_bob';info.d=[0.]*5;info.k=[fx,0.,cx,0.,fy,cy,0.,0.,1.];info.r=[1.,0.,0.,0.,1.,0.,0.,0.,1.];info.p=[fx,0.,cx,0.,0.,fy,cy,0.,0.,0.,1.,0.];info_pub.publish(info)
            self.last_image=frame['time']
    def stop(self):
        if self.native_pacer:self.write('NATIVE_PACER_REQUEST',dict(run_id=self.native_run_id,action='stop'))
        self.write('TWIST_COMMAND',dict(time=self.t,vx=0.,vy=0.,wz=0.));self.sim.stopSimulation();self.sim.setStepping(False)


def main():
    if os.environ.get('ROS_DISTRO')!='lyrical':raise RuntimeError('Source /opt/ros/lyrical/setup.bash; no Jazzy fallback is supported')
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=Bridge();node.shutdown_requested=False
    # Finish an in-flight ZMQ request before cleanup (SIGINT during recv leaves
    # the REQ socket unable to send the final stop command).
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:setattr(node,'shutdown_requested',True))
    try:
        while rclpy.ok() and not node.shutdown_requested:rclpy.spin_once(node,timeout_sec=.05)
    finally:
        node.worker_stop.set();node.worker.join(timeout=10)
        if node.worker.is_alive():node.get_logger().error('Simulator I/O did not stop within 10 s')
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
