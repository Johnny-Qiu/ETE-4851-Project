import rclpy, math, time
from rclpy.node import Node
from nav_msgs.msg import Odometry
rclpy.init(); n=Node('push1m'); st={'p0':None,'p':None}
def cb(m):
    p=(m.pose.pose.position.x, m.pose.pose.position.y)
    if st['p0'] is None: st['p0']=p
    st['p']=p
n.create_subscription(Odometry,'/wheel/odometry',cb,10)
t0=time.time(); last=0
print('ready: push the car 1.00 m forward now', flush=True)
while time.time()-t0<300:
    rclpy.spin_once(n,timeout_sec=0.2)
    if st['p'] and time.time()-last>=2:
        last=time.time(); d=math.dist(st['p0'],st['p'])
        print(f'{time.time()-t0:5.0f} s  odometry moved {d:.3f} m', flush=True)
