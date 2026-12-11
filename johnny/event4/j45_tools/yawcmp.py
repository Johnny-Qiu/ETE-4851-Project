import rclpy, math, time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
def yaw(o): return math.degrees(math.atan2(2*(o.w*o.z+o.x*o.y), 1-2*(o.y**2+o.z**2)))
rclpy.init(); n = Node('yawcmp'); st = {}
n.create_subscription(Imu, '/imu/data', lambda m: st.__setitem__('imu', yaw(m.orientation)), qos_profile_sensor_data)
n.create_subscription(Odometry, '/odometry/filtered', lambda m: st.__setitem__('ekf', yaw(m.pose.pose.orientation)), 10)
n.create_subscription(Odometry, '/wheel/odometry', lambda m: st.__setitem__('whl', yaw(m.pose.pose.orientation)), 10)
t0 = time.time(); last = 0; base = None
print('ready: turn the car by hand about 90 deg left, hold, then back', flush=True)
while time.time() - t0 < 120:
    rclpy.spin_once(n, timeout_sec=.1)
    if 'imu' in st and 'ekf' in st and base is None: base = dict(st)
    if base and time.time() - last >= 1:
        last = time.time()
        d = {k: (st[k] - base[k] + 180) % 360 - 180 for k in st if k in base}
        print(f"{time.time()-t0:5.0f} s  turned: IMU {d.get('imu',0):+6.1f}  EKF {d.get('ekf',0):+6.1f}  wheels {d.get('whl',0):+6.1f}", flush=True)
