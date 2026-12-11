import rclpy, math, time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node("gap2"); got = []
n.create_subscription(LaserScan, "/scan", lambda m: got.append(m), qos_profile_sensor_data)
t = time.time()
while len(got) < 20 and time.time() - t < 10: rclpy.spin_once(n, timeout_sec=0.2)
N = len(got[0].ranges)
for name, a0, a1 in (("+120..+180", 120, 180), ("-180..-150", -180, -150), ("-90..-60 ", -90, -60)):
    lo = int((math.radians(a0) - got[0].angle_min) / got[0].angle_increment); hi = int((math.radians(a1) - got[0].angle_min) / got[0].angle_increment)
    vals = [r for m in got for r in m.ranges[lo:hi]]
    inf = sum(1 for r in vals if math.isinf(r)); nan = sum(1 for r in vals if math.isnan(r)); zero = sum(1 for r in vals if r == 0)
    ok = [r for r in vals if math.isfinite(r) and r > 0]
    print(f"{name}: {len(got)} scans, inf {inf}, nan {nan}, zero {zero}, valid {len(ok)}" + (f" min {min(ok):.2f}" if ok else ""))
print("intensities present:", bool(got[-1].intensities))
