"""Start pose that puts the practice post (seen by the LiDAR) on field post_1; checks post_1 is planned first."""
import json, math, sys
sys.path.insert(0, '/home/swerve/ETE-4851-Project/ros2_ws/src/robot_navigation')
from robot_navigation.trader import plan_posts
rel = json.load(open('/tmp/post_rel.json'))
posts = json.load(open('/home/swerve/ETE-4851-Project/ros2_ws/src/robot_navigation/config/event_posts.json'))
p1 = posts[0]; O = p1['opening']; u = p1['outward']
th = math.atan2(-u[1], -u[0]) - rel['yaw']
c, s = math.cos(th), math.sin(th)
cx = O[0] - (c * rel['x'] - s * rel['y']); cy = O[1] - (s * rel['x'] + c * rel['y'])
est, order = plan_posts((cx, cy), posts, 1.0)
print(f'START x={cx:.3f} y={cy:.3f} yaw={th:.4f}  order={order}')
open('/tmp/j45_start.sh', 'w').write(f'SX={cx:.3f}\nSY={cy:.3f}\nSYAW={th:.4f}\n')
