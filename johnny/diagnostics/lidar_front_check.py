#!/usr/bin/env python3
"""Which raw LiDAR angle faces the car's front? Read-only.

Put one box (or your leg) about 0.5 m straight in front of the car's nose, nothing else within --max-m.
Needs the LiDAR running (start_all.sh or start_lidar.sh). Prints the RAW /scan angle of the nearest return,
i.e. before the dashboard's upside-down flip. Run it a second time with the box on the car's LEFT side so the
flip direction is confirmed too. Send both angles; they set yaw_rad in johnny/config/lidar_mount.json.
    python3 lidar_front_check.py [--max-m 1.0] [--scans 20]
"""
import argparse
import math


def nearest(ranges, angle_min, angle_inc, rmin, rmax):
    best = None
    for i, r in enumerate(ranges):
        if math.isfinite(r) and max(rmin, .05) < r < rmax and (best is None or r < best[0]):
            best = (r, angle_min + i * angle_inc)
    return best


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--max-m', type=float, default=1.0, help='ignore returns farther than this')
    p.add_argument('--scans', type=int, default=20)
    a = p.parse_args()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node('lidar_front_check')
    hits = []

    def on_scan(m):
        b = nearest(m.ranges, m.angle_min, m.angle_increment, m.range_min, min(a.max_m, m.range_max))
        if b:
            hits.append(b)
    node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    waited = 0
    while len(hits) < a.scans and waited < a.scans * 10:
        rclpy.spin_once(node, timeout_sec=.1)
        waited += 1
    node.destroy_node()
    rclpy.shutdown()
    if not hits:
        raise SystemExit(f'No return closer than {a.max_m} m on /scan (is the LiDAR running? is the box close enough?)')
    s = sum(math.sin(t) for _, t in hits); c = sum(math.cos(t) for _, t in hits)
    ang = math.atan2(s, c)
    print(f'{len(hits)} scans: nearest object {sum(r for r, _ in hits)/len(hits):.2f} m at RAW angle '
          f'{math.degrees(ang):+.1f} deg ({ang:+.3f} rad)')


if __name__ == '__main__':
    main()
