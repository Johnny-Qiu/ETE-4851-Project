#!/usr/bin/env python3
"""LiDAR level check on grass (2026-12-10 evening, J36 readout).

J36(c) 12-10 22:54 bag: the scan plane meets the grass in a ring ~3.7 m ahead (4.8 m right, ~10 m left), so
nothing beyond ~4 m in front is visible: a person walking in from 12 m is not seen, and the grass ring is what
makes the "clutter" tracks (Hunter chases nothing, Trader thinks a post is occupied).

Run with the LiDAR on (start_all.sh), car on the grass where it will start, nothing within ~6 m in front:
    python3 ~/ETE-4851-Project/johnny/diagnostics/lidar_level_check.py
Every second: per direction (car frame, 0 = straight ahead, + = left) the share of rays that return and their median
range, plus the down-tilt that range means (atan(lidar height / range)). Shim the LiDAR mount until the open
directions show NO ground ring (hit share low, or only real objects far away). Pass: straight ahead and +-40 deg
show no returns closer than ~10 m in an open field.
"""
import math
import statistics

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

LIDAR_HEIGHT_M = 0.1626        # base_link -> laser z (start_all static TF)
SECTORS = [('LEFT 90', 70, 110), ('front-left 50', 30, 70), ('AHEAD', -20, 20), ('front-right -50', -70, -30),
           ('RIGHT -90', -110, -70)]


class LevelCheck(Node):
    def __init__(self):
        super().__init__('lidar_level_check')
        self.scans = []
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(1.0, self.report)

    def on_scan(self, m):
        pts = []
        for i, r in enumerate(m.ranges):
            a = m.angle_min + i * m.angle_increment
            # laser frame is mounted roll pi, yaw pi (start_all static TF): base angle = pi - a
            b = math.degrees(math.atan2(math.sin(math.pi - a), math.cos(math.pi - a)))
            pts.append((b, r if math.isfinite(r) and r > 0.15 else None))
        self.scans = (self.scans + [pts])[-10:]

    def report(self):
        if not self.scans:
            print('waiting for /scan ...')
            return
        line = []
        for name, lo, hi in SECTORS:
            rays = [r for s in self.scans for b, r in s if lo <= b < hi]
            hits = [r for r in rays if r is not None]
            if not rays:
                continue
            if not hits:
                line.append(f'{name}: no returns (clear)')
                continue
            med = statistics.median(hits)
            tilt = math.degrees(math.atan2(LIDAR_HEIGHT_M, med))
            ring = ' <- GROUND?' if 100 * len(hits) / len(rays) > 50 and med < 9 else ''
            line.append(f'{name}: {100 * len(hits) / len(rays):3.0f}% at {med:4.1f} m (~{tilt:.1f} deg down){ring}')
        print(' | '.join(line), flush=True)


def main():
    rclpy.init()
    node = LevelCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
