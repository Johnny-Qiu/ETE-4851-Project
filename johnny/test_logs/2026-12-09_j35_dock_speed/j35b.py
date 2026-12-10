"""J35: request 0.08 m/s for 5 s, stop 2 s, 0.25 m/s for 5 s (straight, 4ws), via cmd_vel. Arms, always disarms.
Logs drive/status + EKF to ~/test_logs/j35_<time>.csv and prints per-phase throttle / speed / distance."""
import csv, json, math, os, sys, time, rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
n = rclpy.create_node('j35'); st = {}; od = {}
n.create_subscription(String, 'drive/status', lambda m: st.update(json.loads(m.data)), 10)
n.create_subscription(Odometry, 'odometry/filtered', lambda m: od.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y, v=m.twist.twist.linear.x), 10)
pub = n.create_publisher(TwistStamped, 'cmd_vel', 10); en = n.create_client(SetBool, 'drive/enable')
def call(v):
    en.wait_for_service(timeout_sec=3); f = en.call_async(SetBool.Request(data=v)); rclpy.spin_until_future_complete(n, f, timeout_sec=3)
    r = f.result(); print('enable', v, (r.success, r.message) if r else 'no reply', flush=True); return r
plan = [('wait', 0.0, 1.0), ('req 0.30', 0.30, 3.0), ('req 0.40', 0.40, 3.0), ('req 0.50', 0.50, 3.0)]
path = os.path.expanduser(time.strftime('~/test_logs/j35b_%Y%m%d_%H%M%S.csv'))
w = csv.writer(open(path, 'w', newline='')); w.writerow(['t', 'phase', 'req', 'throttle', 'v_base', 'v_ekf', 'x', 'y', 'state', 'reason', 'safety_stop'])
armed = False; t0 = time.monotonic(); summ = []
try:
    end = time.monotonic() + 3
    while (not st or not od) and time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.1)
    if not st or not od: print('no drive/status or EKF'); sys.exit(1)
    r = call(True); armed = bool(r and r.success)
    if not armed: sys.exit(1)
    for name, v, dur in plan:
        p0 = dict(od); thr = []; vb = []; ve = []; pend = time.monotonic() + dur
        while time.monotonic() < pend:
            m = TwistStamped(); m.header.stamp = n.get_clock().now().to_msg(); m.header.frame_id = 'base_link'; m.twist.linear.x = v
            pub.publish(m); rclpy.spin_once(n, timeout_sec=0.05)
            thr.append(st.get('throttle') or 0.0); vb.append(st.get('v') or 0.0); ve.append(od.get('v', 0.0))
            w.writerow([round(time.monotonic() - t0, 2), name, v, st.get('throttle'), st.get('v'), round(od.get('v', 0), 3), round(od['x'], 3), round(od['y'], 3), st.get('state'), st.get('reason'), st.get('safety_stop')])
        d = math.hypot(od['x'] - p0['x'], od['y'] - p0['y'])
        line = f"{name:9s}: throttle mean {sum(thr)/len(thr):+.3f} max {max(thr, key=abs):+.3f}  v_base mean {sum(vb)/len(vb):.3f} max {max(vb):.3f}  v_ekf mean {sum(ve)/len(ve):.3f}  moved {d:.3f} m in {dur:.0f} s"
        print(line, flush=True); summ.append(line)
        if v > 0 and max(vb) > 0.10: print('MOVES by itself at', name); break
except KeyboardInterrupt:
    print('Interrupted.')
finally:
    for _ in range(3):
        m = TwistStamped(); m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m)
    if armed: call(False)
    print('log', path)
