import rclpy, math, json, time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node("gap"); got = []
n.create_subscription(LaserScan, "/scan", lambda m: got.append(m), qos_profile_sensor_data)
t = time.time()
while len(got) < 3 and time.time() - t < 8: rclpy.spin_once(n, timeout_sec=0.2)
m = got[-1]; R = m.ranges; N = len(R)
print("beams", N, "valid", sum(1 for r in R if math.isfinite(r) and r > 0.05))
print("laser-frame sectors (30 deg): valid count / median / min range")
for k in range(12):
    seg = sorted(r for r in R[k*N//12:(k+1)*N//12] if math.isfinite(r) and r > 0.05)
    a = math.degrees(m.angle_min) + k*30
    med = seg[len(seg)//2] if seg else float('nan'); mn = seg[0] if seg else float('nan')
    print(f"  {a:+5.0f}..{a+30:+5.0f}: {len(seg):3d}  med {med:.2f}  min {mn:.2f}")
print(json.load(open("/home/swerve/ETE-4851-Project/johnny/config/lidar_mount.json")))
