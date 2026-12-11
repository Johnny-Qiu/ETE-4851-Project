import json, math, sys, statistics
sys.path.insert(0, '/home/swerve/ETE-4851-Project/johnny/event4')
import post_fit_check as P, lidar_mount
scans, src = P.grab_scans(5, 10., lidar_mount.load())
post = json.loads(P.POSTS_FILE.read_text())[0]
best = None
for xx in [1.6, 2.0, 2.4, 2.8, 3.2, 3.6, 4.0, 4.4]:
    for yy in [-0.3, 0.0, 0.3]:
        fits = P.fit_scans(scans[:3], post, (xx, yy, 0.))
        good = [f for f in fits if f is not None and f.good()]
        if len(good) >= 2:
            g = good[0]
            if best is None or g.rms < best.rms: best = g
if best is None: print('POST NOT FOUND'); sys.exit()
fits = P.fit_scans(scans, post, best.pose)
good = [f for f in fits if f is not None and f.good()]
x = statistics.median(f.pose[0] for f in good); y = statistics.median(f.pose[1] for f in good)
yw = statistics.median(f.pose[2] for f in good)
print(f'POST opening at {x:.3f} m ahead, {y:+.3f} m left, post yaw {math.degrees(yw):+.1f} deg ({len(good)}/5 good)')
json.dump(dict(x=x, y=y, yaw=yw), open('/tmp/post_rel.json', 'w'))
