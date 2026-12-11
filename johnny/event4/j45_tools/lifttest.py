import json, subprocess, time, statistics as S, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('lifttest'); rows = []
n.create_subscription(String, '/scan_filter/status', lambda m: rows.append((time.time(), json.loads(m.data))), 10)
def spin(s):
    end = time.time() + s
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
def beep(k, d=0.25):
    for _ in range(k):
        subprocess.run(['gpioset', '-c', 'gpiochip0', '-t', f'{int(d*1000)}ms,0', 'GPIO26=1']); spin(0.25)
spin(15)
marks = {}
for name, k in (('flat', 1), ('left_up', 2), ('front_up', 3)):
    beep(k); marks[name] = time.time(); spin(12)
beep(4, 0.4)
def phase(name):
    t0 = marks[name] + 5; t1 = marks[name] + 12
    sel = [d for t, d in rows if t0 <= t <= t1]
    fits = [d['fit_deg'] for d in sel if d['fit_deg']]; imus = [d['imu_roll_pitch_deg'] for d in sel if d['imu_roll_pitch_deg']]
    med = lambda xs, i: round(S.median(x[i] for x in xs), 2) if xs else None
    return dict(n=len(sel), fits=len(fits), cone=med(fits, 0), nose_down=med(fits, 1), left_down=med(fits, 2),
                roll=med(imus, 0), pitch=med(imus, 1))
res = {k: phase(k) for k in marks}
for k, v in res.items(): print(k, v)
json.dump(res, open('/tmp/lifttest.json', 'w'))
