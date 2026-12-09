#!/usr/bin/env python3
"""Event 4 post fit on the REAL LiDAR (read-only, never arms): does robot_perception.post_fit find a U-post where a
tape measure says it is? Run it after J34 (new LiDAR on the same mount) and before any grass docking test.

Setup: car DISARMED, parked facing a real U-post (or a cardboard copy: 0.81 m wide, 0.41 m deep, pocket 0.41 m wide
x 0.20 m deep) with the opening toward the car. Tape from the car's CENTRE (base_link: midway between the axles,
on the centreline) straight ahead to the middle of the post's opening, e.g. 2.00 m. Nothing else within 1 m of the U.

  Pi:     python3 ~/ETE-4851-Project/johnny/diagnostics/post_fit_check.py --ahead 2.00
          (start_all.sh running = /scan + the base_link -> laser TF; --left 0.3 if the opening is 0.3 m to the left,
           --yaw-deg 10 if the post is turned 10 deg counter-clockwise as seen from above)
  Laptop: python johnny/diagnostics/post_fit_check.py --ahead 2.00 --scans <saved scans.json>   (replay, no ROS)

Each scan is fitted with the same search window the car uses on its first look (+-0.5 m, +-12 deg).
PASS = >= 80 % of the scans give a good fit (FitResult.good: >= 15 inliers, rms <= 2.5 cm, <= 3 rays through the U)
and the median fitted pose is within 0.05 m and 4 deg of the taped one. A pose off by ~0.2 m along x = the fit
latched onto the pocket back wall instead of the front face; left/right swapped = mount mirrored (lidar_mount.json
upside_down). Scans are saved to ~/test_logs/postfit_<time>/scans.json: send that folder with the output.
"""
import argparse
import json
import math
import statistics
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
JOHNNY = HERE.parent
REPO = JOHNNY.parent
sys.path.insert(0, str(JOHNNY))
sys.path.insert(0, str(REPO / 'ros2_ws' / 'src' / 'robot_perception'))
import lidar_mount  # noqa: E402
from robot_perception.post_fit import fit_post, scan_to_rays  # noqa: E402

POSTS_FILE = REPO / 'ros2_ws' / 'src' / 'robot_navigation' / 'config' / 'event_posts.json'
POS_TOL_M, YAW_TOL_DEG, MIN_GOOD = .05, 4., .8


def mount_from_json(m):
    """lidar_mount.load() -> (xyz, quaternion x, y, z, w) of base_link <- laser (roll pi if upside down, then yaw)."""
    yaw = m.get('yaw') or 0.
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    if m.get('roll'):
        q = (cy, sy, 0., 0.)    # yaw(z) * roll(pi about x) = (cos y/2, sin y/2, 0, 0) in (x, y, z, w)
    else:
        q = (0., 0., sy, cy)
    return (m['x'], m['y'], m['z']), q


def fit_scans(scans, post, prior):
    """scans = dicts with angle_min, angle_increment, range_min, range_max, ranges, mount_xyz, mount_q."""
    out = []
    for s in scans:
        rngs = [math.inf if r is None else r for r in s['ranges']]
        a, r, lidar = scan_to_rays(s['angle_min'], s['angle_increment'], rngs, s['range_min'], s['range_max'],
                                   s['mount_xyz'], s['mount_q'])
        out.append(fit_post(a, r, prior, post, lidar))
    return out


def verdict(fits, prior):
    lines = []
    good = [f for f in fits if f is not None and f.good()]
    for i, f in enumerate(fits):
        lines.append(f'scan {i:2d}: ' + ('post not in view' if f is None else f"{'good' if f.good() else 'BAD '} {f!r}"))
    if not good:
        return False, lines + ['FAIL post_fit: no good fit in %d scans' % len(fits)]
    x = statistics.median(f.pose[0] for f in good)
    y = statistics.median(f.pose[1] for f in good)
    yaw = math.degrees(statistics.median(f.pose[2] for f in good))
    dx, dy, dyaw = x - prior[0], y - prior[1], yaw - math.degrees(prior[2])
    share = len(good) / len(fits)
    ok = share >= MIN_GOOD and math.hypot(dx, dy) <= POS_TOL_M and abs(dyaw) <= YAW_TOL_DEG
    hint = ''
    if not ok and abs(dx + .2032) < .08 and abs(dy) < .05:
        hint = ' -> ~0.2 m short: fitted the pocket back wall as the front face'
    elif not ok and abs(dy) > .05 and abs(y + prior[1]) < .05 and abs(prior[1]) > .05:
        hint = ' -> left/right swapped: check upside_down in lidar_mount.json'
    lines.append(f"{'PASS' if ok else 'FAIL'} post_fit: {len(good)}/{len(fits)} good, median pose ({x:.3f}, {y:.3f}, "
                 f"{yaw:.1f} deg) vs taped ({prior[0]:.3f}, {prior[1]:.3f}, {math.degrees(prior[2]):.1f} deg): "
                 f"off {math.hypot(dx, dy):.3f} m, {dyaw:+.1f} deg{hint}")
    return ok, lines


def grab_scans(n, timeout_s, mount_json):
    """n LaserScans from /scan + the base_link <- laser TF (lidar_mount.json if the TF is missing)."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node('post_fit_check')
    msgs = []
    node.create_subscription(LaserScan, '/scan', msgs.append, qos_profile_sensor_data)
    tf_buf = None
    try:
        from tf2_ros import Buffer, TransformListener
        tf_buf = Buffer(); TransformListener(tf_buf, node)
    except ImportError:
        pass
    end = time.monotonic() + timeout_s
    while len(msgs) < n + 2 and time.monotonic() < end:   # +2: let the TF listener fill
        rclpy.spin_once(node, timeout_sec=.05)
    xyz, q, src = *mount_from_json(mount_json), 'lidar_mount.json'
    if tf_buf is not None and msgs:
        try:
            t = tf_buf.lookup_transform('base_link', msgs[-1].header.frame_id, Time()).transform
            xyz = (t.translation.x, t.translation.y, t.translation.z)
            q, src = (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w), 'TF'
        except Exception:   # noqa: BLE001 (any tf2 lookup error = fall back to the json)
            pass
    node.destroy_node()
    rclpy.shutdown()
    scans = [dict(angle_min=m.angle_min, angle_increment=m.angle_increment, range_min=m.range_min,
                  range_max=m.range_max, ranges=[r if math.isfinite(r) else None for r in m.ranges],
                  mount_xyz=list(xyz), mount_q=list(q), frame=m.header.frame_id) for m in msgs[-n:]]
    return scans, src


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--ahead', type=float, required=True, help='car centre -> middle of the post opening, straight ahead (m)')
    p.add_argument('--left', type=float, default=0., help='opening this far LEFT of the car centreline (m)')
    p.add_argument('--yaw-deg', type=float, default=0., help='post turned this much counter-clockwise (deg)')
    p.add_argument('--n', type=int, default=10, help='scans to fit')
    p.add_argument('--scans', help='replay a saved scans.json instead of listening to /scan')
    a = p.parse_args(argv)
    post = json.loads(POSTS_FILE.read_text())[0]     # all four U-posts are the same shape
    prior = (a.ahead, a.left, math.radians(a.yaw_deg))
    if a.scans:
        scans, src = json.loads(Path(a.scans).read_text()), 'file'
    else:
        scans, src = grab_scans(a.n, 10., lidar_mount.load())
        if not scans:
            print('FAIL post_fit: no /scan in 10 s (start_all.sh running? LiDAR plugged in?)')
            return 1
        folder = Path.home() / 'test_logs' / time.strftime('postfit_%Y%m%d_%H%M%S')
        folder.mkdir(parents=True, exist_ok=True)
        (folder / 'scans.json').write_text(json.dumps(scans))
        print(f'INFO saved {len(scans)} scans -> {folder / "scans.json"}')
    print(f'INFO mount from {src}: xyz {tuple(round(v, 4) for v in scans[0]["mount_xyz"])} '
          f'q {tuple(round(v, 3) for v in scans[0]["mount_q"])}, {len(scans[0]["ranges"])} rays, '
          f'step {math.degrees(scans[0]["angle_increment"]):.2f} deg')
    ok, lines = verdict(fit_scans(scans, post, prior), prior)
    print('\n'.join(lines))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
