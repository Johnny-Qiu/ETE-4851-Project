"""No-/clock Nav2/event launch acceptance with synthetic stationary feedback.

Local ROS domain 117 only, no simulator, base, hardware or arming connection.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import TransformStamped,TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster

ROOT=Path(__file__).resolve().parents[3]


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args()
    if os.environ.get('WSL_DISTRO_NAME')!='AGV-Lyrical' or os.environ.get('ROS_DOMAIN_ID')!='117':raise RuntimeError('Dedicated AGV-Lyrical/domain117 required')
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    rclpy.init();node=Node('events_wallclock_probe');commands=[];statuses=[];nav_commands=[]
    node.create_subscription(TwistStamped,'/cmd_vel',lambda m:commands.append(dict(wall=time.monotonic(),v=m.twist.linear.x,w=m.twist.angular.z)),10)
    node.create_subscription(TwistStamped,'/nav2/cmd_vel',lambda m:nav_commands.append(m),10)
    node.create_subscription(String,'/simulation/game_status',lambda m:statuses.append(json.loads(m.data)),10)
    odom=node.create_publisher(Odometry,'/odometry/filtered',10);scan=node.create_publisher(LaserScan,'/scan',10)
    observations=node.create_publisher(String,'/simulation/game_observations',10)
    dynamic=TransformBroadcaster(node);static=StaticTransformBroadcaster(node)
    transform=TransformStamped();transform.header.frame_id='map';transform.child_frame_id='odom';transform.transform.rotation.w=1.
    static.sendTransform(transform)
    start_stamp=None;started=False;heartbeat=True;last_scan=0.
    def spin(duration):
        nonlocal last_scan
        deadline=time.monotonic()+duration
        while time.monotonic()<deadline:
            stamp=node.get_clock().now();msg=Odometry();msg.header.stamp=stamp.to_msg();msg.header.frame_id='odom';msg.child_frame_id='base_link';msg.pose.pose.orientation.w=1.;odom.publish(msg)
            tf=TransformStamped();tf.header.stamp=stamp.to_msg();tf.header.frame_id='odom';tf.child_frame_id='base_link';tf.transform.rotation.w=1.;dynamic.sendTransform(tf)
            if time.monotonic()-last_scan>.1:
                msg=LaserScan();msg.header.stamp=stamp.to_msg();msg.header.frame_id='base_link';msg.angle_min=-math.pi;msg.angle_max=math.pi;msg.angle_increment=math.pi/180;msg.range_min=.05;msg.range_max=12.;msg.ranges=[math.inf]*361;scan.publish(msg);last_scan=time.monotonic()
            if heartbeat:
                value=dict(start=started,tracks=[],occupied_posts=[],tags={})
                if start_stamp is not None:value['referee_start_s']=start_stamp
                observations.publish(String(data=json.dumps(value)))
            rclpy.spin_once(node,timeout_sec=.01);time.sleep(.015)
    names=['map_server','controller_server','planner_server','behavior_server','bt_navigator']
    states={name:node.create_client(GetState,'/'+name+'/get_state') for name in names}
    parameters={name:node.create_client(GetParameters,'/'+name+'/get_parameters') for name in names+['navigation_lifecycle','event_runner','local_costmap/local_costmap','global_costmap/global_costmap']}
    child=None;log=(out/'launch.log').open('w');result=dict(success=False,clock_publisher=False,fixture='stationary TF/odom/clear scan only; no hardware node')
    try:
        child=subprocess.Popen(['ros2','launch','robot_navigation','events_car.launch.py',f'geometry_file:={ROOT}/johnny/config/robot_geometry.json',
            f'geofence_map_file:={ROOT}/simulation/coppeliasim/maps/events34_geofence.yaml',f'exit_map_file:={ROOT}/simulation/coppeliasim/maps/events34.yaml'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        replies={};deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            spin(.1)
            for name,client in states.items():
                future=replies.get(name)
                if future is None and client.service_is_ready():replies[name]=client.call_async(GetState.Request())
                elif future is not None and future.done() and future.result().current_state.id!=3:replies[name]=None
            if len(replies)==len(names) and all(f and f.done() and f.result().current_state.id==3 for f in replies.values()):break
        checks=dict(nav2_all_active=len(replies)==len(names) and all(f and f.done() and f.result().current_state.id==3 for f in replies.values()),
                    prestart_zero=bool(commands) and all(row['v']==row['w']==0. for row in commands))
        reads={}
        for name,client in parameters.items():
            if not client.service_is_ready():reads[name]=None;continue
            req=GetParameters.Request();req.names=['use_sim_time'];future=client.call_async(req);spin(.15)
            reads[name]=future.result().values[0].bool_value if future.done() else None
        checks['all_nodes_wall_clock']=all(v is False for v in reads.values())
        final_publishers=sorted(set(info.node_name for info in node.get_publishers_info_by_topic('/cmd_vel')))
        checks['single_command_authority']=final_publishers==['event_runner']
        checks['nav2_remapped']=any(info.node_name=='controller_server' for info in node.get_publishers_info_by_topic('/nav2/cmd_vel'))
        checks['no_simulator_or_hardware_node']=not any(any(term in name for term in ('coppelia','base_node','game_adapter','simulation_game_inputs')) for name,ns in node.get_node_names_and_namespaces())
        started=True;start_stamp=node.get_clock().now().nanoseconds*1e-9
        deadline=time.monotonic()+5
        while time.monotonic()<deadline and not any(row['v']>0 for row in commands):spin(.1)
        checks['explicit_start_forwards_fresh_nav2']=any(row['v']>0 for row in commands) and bool(statuses)
        heartbeat=False;lost=time.monotonic();spin(.7)
        tail=[row for row in commands if row['wall']>lost+.4]
        checks['heartbeat_loss_zero_straight']=bool(tail) and all(row['v']==row['w']==0. for row in tail)
        heartbeat=True;started=False;spin(.4)
        tail=commands[-5:];checks['reset_revokes_start']=all(row['v']==row['w']==0. for row in tail)
        result.update(success=all(checks.values()),checks=checks,use_sim_time_readback=reads,cmd_vel_publishers=final_publishers,
                      command_count=len(commands),nav2_command_count=len(nav_commands),states=sorted(set(row['state'] for row in statuses)))
    except Exception as exc:result['error']=str(exc)
    finally:
        if child and child.poll() is None:
            os.killpg(child.pid,signal.SIGINT)
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
            result['launch_exit_code']=child.returncode
        log.close();node.destroy_node();rclpy.shutdown()
        (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    if not result['success']:raise SystemExit(1)


if __name__=='__main__':main()
