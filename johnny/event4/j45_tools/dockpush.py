"""Hand-push dock calibration (car disarmed): LiDAR post fit vs E1 odometry vs IMU heading, logged per scan."""
import sys, math, time, json, threading, re, csv
sys.path.insert(0, '/home/swerve/ETE-4851-Project/johnny/event4')
import post_fit_check as P, lidar_mount, serial
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
POST = json.loads(P.POSTS_FILE.read_text())[0]
DEPTH, NOSE, CPM = 0.2032, 0.17, 5783.0
xyz, q = P.mount_from_json(lidar_mount.load())
st = dict(e1=0, h=None, prev=None)
def ser():
    s = serial.Serial("/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_0671FF575251717867104619-if02", 115200, timeout=.3, exclusive=True)
    while True:
        f = dict(re.findall(r'(\w+)=([^\s]+)', s.readline().decode(errors='replace')))
        if 'E1' in f:
            e = int(f['E1'])
            if st['prev'] is not None: st['e1'] += (e - st['prev'] + 32768) % 65536 - 32768
            st['prev'] = e
        if 'H' in f: st['h'] = float(f['H'])
threading.Thread(target=ser, daemon=True).start()
out = open(sys.argv[1], 'w', newline=''); w = csv.writer(out)
w.writerow(['t', 'fit_ok', 'open_x', 'lat_y', 'yaw_deg', 'rms', 'nose_to_wall', 'e1_m', 'imu_h'])
rclpy.init(); n = rclpy.create_node('dockpush'); t0 = time.time(); prior = [1.0, 0.0, 0.0]; last = 0
def cb(m):
    global last
    sc = dict(angle_min=m.angle_min, angle_increment=m.angle_increment, range_min=m.range_min, range_max=m.range_max,
              ranges=[r if math.isfinite(r) else None for r in m.ranges], mount_xyz=list(xyz), mount_q=list(q))
    f = P.fit_scans([sc], POST, tuple(prior))[0]
    ok = f is not None and f.good()
    if ok: prior[:] = list(f.pose)
    x, y, yw = (f.pose if f is not None else (math.nan,) * 3)
    gap = x + DEPTH - NOSE
    row = [round(time.time() - t0, 2), int(ok), round(x, 3), round(y, 3), round(math.degrees(yw), 1),
           round(f.rms, 3) if f is not None else '', round(gap, 3), round(st['e1'] / CPM, 3), st['h']]
    w.writerow(row); out.flush()
    if time.time() - last > 1.0:
        last = time.time()
        print(f"{row[0]:6.1f} s  fit {'OK ' if ok else 'BAD'}  nose->wall {gap:+.3f} m  lateral {y:+.3f}  yaw {row[4]:+5.1f}  | E1 {row[7]:+.3f} m  IMU {st['h']}", flush=True)
n.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
end = time.time() + 900
while time.time() < end: rclpy.spin_once(n, timeout_sec=.1)
