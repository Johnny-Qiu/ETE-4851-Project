"""Dock run + hand-assist log: LiDAR post fit vs /wheel/odometry (E1) vs /imu/data yaw, per scan (no serial port)."""
import sys, math, time, json, csv
sys.path.insert(0, '/home/swerve/ETE-4851-Project/johnny/event4')
import post_fit_check as P, lidar_mount
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
POST = json.loads(P.POSTS_FILE.read_text())[0]
DEPTH, NOSE = 0.2032, 0.17
xyz, q = P.mount_from_json(lidar_mount.load())
st = dict(od=None, d=0.0, yaw=None)
def on_odom(m):
    p = (m.pose.pose.position.x, m.pose.pose.position.y)
    if st['od'] is not None: st['d'] += math.dist(p, st['od'])
    st['od'] = p
def on_imu(m):
    o = m.orientation; st['yaw'] = math.degrees(math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y ** 2 + o.z ** 2)))
out = open(sys.argv[1], 'w', newline=''); w = csv.writer(out)
w.writerow(['t', 'fit_ok', 'open_x', 'lat_y', 'yaw_deg', 'rms', 'nose_to_wall', 'odom_path_m', 'imu_yaw'])
rclpy.init(); n = rclpy.create_node('dockpush_ros'); t0 = time.time(); prior = [3.0, 0.0, 0.0]; last = [0]
def cb(m):
    sc = dict(angle_min=m.angle_min, angle_increment=m.angle_increment, range_min=m.range_min, range_max=m.range_max,
              ranges=[r if math.isfinite(r) else None for r in m.ranges], mount_xyz=list(xyz), mount_q=list(q))
    f = P.fit_scans([sc], POST, tuple(prior))[0]
    ok = f is not None and f.good()
    if ok: prior[:] = list(f.pose)
    x, y, yw = (f.pose if f is not None else (math.nan,) * 3)
    row = [round(time.time() - t0, 2), int(ok), round(x, 3), round(y, 3), round(math.degrees(yw), 1),
           round(f.rms, 3) if f is not None else '', round(x + DEPTH - NOSE, 3), round(st['d'], 3),
           round(st['yaw'], 1) if st['yaw'] is not None else '']
    w.writerow(row); out.flush()
    if time.time() - last[0] > 1.0:
        last[0] = time.time()
        print(f"{row[0]:6.1f} s fit {'OK ' if ok else 'BAD'} nose->wall {row[6]:+.3f} lat {y:+.3f} yaw {row[4]:+5.1f} | odom path {row[7]:.3f} imu {row[8]}", flush=True)
n.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
n.create_subscription(Odometry, '/wheel/odometry', on_odom, 10)
n.create_subscription(Imu, '/imu/data', on_imu, qos_profile_sensor_data)
end = time.time() + float(sys.argv[2])
while time.time() < end: rclpy.spin_once(n, timeout_sec=.1)
