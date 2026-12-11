"""During a run: non-post tracks within 2.2 m of the post_1 opening or moving > 0.1 m/s anywhere, for 45 s."""
import json, math, rclpy, time
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('trackrec'); O = (7.907, 7.907); t0 = time.time(); out = open('/tmp/j45_tracks.txt', 'w')
def cb(m):
    for tr in json.loads(m.data)['tracks']:
        if tr['known_post'] or tr['grey_block']: continue
        r = math.hypot(tr['x'] - O[0], tr['y'] - O[1]); sp = math.hypot(tr['vx'], tr['vy'])
        if r < 2.2 or sp > .1:
            out.write(f"{time.time()-t0:5.1f} {tr['id']} ({tr['x']:.2f},{tr['y']:.2f}) r={r:.2f} speed={sp:.2f} "
                      f"{tr['length']:.2f}x{tr['width']:.2f} moving_for={tr['moving_for']}\n")
n.create_subscription(String, '/perception/tracks', cb, 10)
while time.time() - t0 < 100: rclpy.spin_once(n, timeout_sec=0.1)
out.close()
