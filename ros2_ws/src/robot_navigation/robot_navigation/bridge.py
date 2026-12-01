"""Linux ROS 2 Lyrical bridge, matching INTERFACES.md. No hardware writes.

Default: raw sensors only, using the real-car EKF externally. Explicit truth mode
is available solely for scene/TF bringup and must not run beside an EKF.
"""
import json
import math
import os
import socket
import time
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
from .bridge_math import image_bgr,finite_command,ranges_front_only,command_is_fresh,relative_imu_quaternion
from robot_description.geometry import sha256,load_mount
from .calibration import steps_due,profile


class Bridge(Node):
    def __init__(self):
        super().__init__('coppelia_bridge')
        for name,value in [('sim_host','127.0.0.1'),('sim_port',23000),('truth_localization',False),('camera_hz',30.),('surface','grass'),('steering_center_to_lock_s',0.),('drift_deg_per_5m',19.),('imu_heading_mode','gyro_only'),('geometry_file',''),('lidar_mount_file',''),('calibration_file','')]:self.declare_parameter(name,value)
        host=self.get_parameter('sim_host').value;port=self.get_parameter('sim_port').value
        with socket.create_connection((host,port),timeout=5):pass
        self.client=RemoteAPIClient(host=host,port=port);self.client.timeout=10
        self.sim=self.client.require('sim');s=self.sim
        if s.getSimulationState()!=s.simulation_stopped:raise RuntimeError('Load and stop AGV_Events34_Lyrical.ttt before launching')
        self.body=s.getObject('/AGV');self.cfg=self.read('LYRICAL_CONFIG')
        if not self.cfg:raise RuntimeError('Legacy scene: rebuild the geometry-driven Lyrical scene')
        for key,tag in [('geometry_file','source_geometry_sha256'),('lidar_mount_file','source_lidar_sha256')]:
            if sha256(self.get_parameter(key).value)!=self.cfg[tag]:raise RuntimeError(key+' differs from the built scene; rebuild before launching')
        mount=load_mount(self.get_parameter('lidar_mount_file').value,self.get_parameter('calibration_file').value)
        if abs(mount['resolved_yaw_rad']-self.cfg['lidar']['resolved_yaw_rad'])>1e-8:raise RuntimeError('Scene and target LiDAR yaw calibration differ; rebuild with --calibration')
        self.cfg['plant']=profile(self.cfg['geometry'],self.get_parameter('surface').value,
                                  self.get_parameter('steering_center_to_lock_s').value,
                                  self.get_parameter('drift_deg_per_5m').value)
        self.write('LYRICAL_CONFIG',self.cfg)
        self.imu_mode=self.get_parameter('imu_heading_mode').value
        if self.imu_mode not in ('gyro_only','relative','disabled'):raise ValueError('imu_heading_mode must be gyro_only, relative or disabled')
        self.initial_imu_yaw=None;self.base=s.getObject('/AGV/base_link')
        self.truth=self.get_parameter('truth_localization').value
        self.pubs={key:self.create_publisher(typ,topic,qos_profile_sensor_data if key in ['scan','imu'] else 10) for key,topic,typ in [
            ('encoders','/simulation/encoders',String),('clock','/clock',Clock),('wheel','/wheel/odometry',Odometry),('imu','/imu/data',Imu),('scan','/scan',LaserScan),('status','/drive/status',String),('joints','/joint_states',JointState)]}
        self.cameras={}
        for name in ('front','rear'):
            topic='/camera_wide/'+name
            self.cameras[name]=(s.getObject('/AGV/base_link/camera_'+name),self.create_publisher(Image,topic+'/image_raw',qos_profile_sensor_data),self.create_publisher(CameraInfo,topic+'/camera_info',qos_profile_sensor_data))
        if self.truth:
            self.pubs['filtered']=self.create_publisher(Odometry,'/odometry/filtered',10);self.tf=TransformBroadcaster(self)
            self.get_logger().warning('TRUTH MODE: ideal /odometry/filtered and map/odom/base TF; do not launch hardware EKF/localization simultaneously')
        self.create_subscription(TwistStamped,'/cmd_vel',self.command,10)
        self.last_command=None;self.last_scan=-1.;self.last_state=-1.;self.last_image=-1.;self.next_truth=0.;self.last_feedback_time=None;self.encoder_pose=[0.,0.,0.];self.t=0.
        self.write('SENSOR_OPTIONS',dict(cameraHz=self.get_parameter('camera_hz').value,images=True))
        s.setStepping(True);s.startSimulation()
        # Physics/wall pacing is independent of command and sensor frequencies.
        self.physics_dt=float(s.getFloatParam(s.floatparam_simulation_time_step))
        self.wall_start=time.monotonic();self.last_imu=-1.;self.last_write=-1.;self.sent_vx=0.
        self.timer=self.create_timer(self.physics_dt,self.tick,clock=RosClock(clock_type=ClockType.STEADY_TIME))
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
    def tick(self):
        s=self.sim
        if s.getSimulationState()==s.simulation_stopped:return
        cmd=self.last_command
        if cmd and command_is_fresh(cmd[0],cmd[1],self.t,time.monotonic()):_,_,vx,vy,wz=cmd
        else:vx,vy,wz=0.,0.,0.
        if self.t-self.last_write>=1/self.cfg['geometry']['command_rate_hz']-1e-6 or (vx==0 and self.sent_vx!=0):
            self.write('TWIST_COMMAND',dict(time=self.t,vx=vx,vy=vy,wz=wz));self.last_write=self.t;self.sent_vx=vx
        due=steps_due(time.monotonic()-self.wall_start,self.t,self.physics_dt)
        if not due:return
        for _ in range(due):s.step()
        self.t=float(s.getSimulationTime());clock=Clock();clock.clock.sec=int(self.t);clock.clock.nanosec=int((self.t-int(self.t))*1e9);self.pubs['clock'].publish(clock)
        state=self.read('SIM_STATE')
        if state and state['time']!=self.last_state:
            dt=0. if self.last_feedback_time is None else state['time']-self.last_feedback_time;self.last_feedback_time=state['time']
            x,y,a=self.encoder_pose;mid=a+state['wheelWz']*dt/2;x+=state['wheelVx']*math.cos(mid)*dt;y+=state['wheelVx']*math.sin(mid)*dt;a+=state['wheelWz']*dt;self.encoder_pose=[x,y,a]
            msg=Odometry();self.stamp(msg,state['time'],'odom');msg.child_frame_id='base_link';msg.pose.pose.position.x=x;msg.pose.pose.position.y=y;msg.pose.pose.orientation.z=math.sin(a/2);msg.pose.pose.orientation.w=math.cos(a/2)
            msg.twist.twist.linear.x=float(state['wheelVx']);msg.twist.twist.linear.y=0.;msg.twist.twist.angular.z=float(state['wheelWz']);self.pubs['wheel'].publish(msg)
            self.pubs['encoders'].publish(String(data=json.dumps({key:state[key] for key in ('time','frontEncoderCounts','rearEncoderCounts','frontEncoderVx','rearEncoderVx','encoderCountsPerMeter')})))
            joints=JointState();self.stamp(joints,state['time'],'base_link');joints.name=state['jointNames'];joints.position=state['jointPositions'];joints.velocity=state['jointVelocities'];self.pubs['joints'].publish(joints)
            status=String();status.data=state['status'];self.pubs['status'].publish(status);self.last_state=state['time']
        if self.truth and state and self.t>=self.next_truth-.001:
            self.next_truth+=.05;pose=s.getObjectPose(self.base,-1);v,w=s.getObjectVelocity(self.body);q=pose[3:];yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
            msg=Odometry();self.stamp(msg,self.t,'odom');msg.child_frame_id='base_link';msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=pose[:3];msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w=q
            msg.twist.twist.linear.x=v[0]*math.cos(yaw)+v[1]*math.sin(yaw);msg.twist.twist.linear.y=-v[0]*math.sin(yaw)+v[1]*math.cos(yaw);msg.twist.twist.angular.z=w[2];self.pubs['filtered'].publish(msg)
            tf=TransformStamped();tf.header=msg.header;tf.child_frame_id='base_link';tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=pose[:3];tf.transform.rotation=msg.pose.pose.orientation
            identity=TransformStamped();self.stamp(identity,self.t,'map');identity.child_frame_id='odom';identity.transform.rotation.w=1.;self.tf.sendTransform([identity,tf])
        scan=self.read('SCAN')
        if scan and scan['time']!=self.last_scan:
            msg=LaserScan();self.stamp(msg,scan['time'],'laser');msg.angle_min=float(scan['angleMin']);msg.angle_increment=float(scan['angleIncrement']);msg.angle_max=msg.angle_min+359*msg.angle_increment;msg.range_min=.04;msg.range_max=12.;msg.scan_time=.1
            m=self.cfg['lidar'];msg.ranges=ranges_front_only(scan['ranges'],msg.angle_min,msg.angle_increment,m['resolved_yaw_rad'],m['upside_down']);self.pubs['scan'].publish(msg);self.last_scan=scan['time']
        imu=self.read('IMU')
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
        images=self.read('IMAGES')
        if images and images['time']!=self.last_image:
            for name,(h,pub,info_pub) in self.cameras.items():
                raw,res=s.getVisionSensorImg(h);width,height=res;msg=Image();self.stamp(msg,images['time'],'camera_'+name+'_optical');msg.width=width;msg.height=height;msg.encoding='bgr8';msg.step=width*3;msg.data=image_bgr(raw,width,height);pub.publish(msg)
                info=CameraInfo();info.header=msg.header;info.width=width;info.height=height;f=width/(2*math.tan(math.radians(self.cfg['cameraFovDegrees'])/2));cx=(width-1)/2;cy=(height-1)/2;info.distortion_model='plumb_bob';info.d=[0.]*5;info.k=[f,0.,cx,0.,f,cy,0.,0.,1.];info.r=[1.,0.,0.,0.,1.,0.,0.,0.,1.];info.p=[f,0.,cx,0.,0.,f,cy,0.,0.,0.,1.,0.];info_pub.publish(info)
            self.last_image=images['time']
    def stop(self):
        self.write('TWIST_COMMAND',dict(time=self.t,vx=0.,vy=0.,wz=0.));self.sim.stopSimulation();self.sim.setStepping(False)


def main():
    if os.environ.get('ROS_DISTRO')!='lyrical':raise RuntimeError('Source /opt/ros/lyrical/setup.bash; no Jazzy fallback is supported')
    rclpy.init();node=Bridge()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.stop();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
