#!/usr/bin/env python3
"""Side-by-side video: the same recorded LiDAR scans without and with the IMU-aided grass filter (offline replay).

    python johnny/diagnostics/grass_filter_replay.py <bag dir> <start s> <end s> OUT.mp4 [--fps 20] [--title ...]

Left : raw /scan + the "robots" the car's tracker makes from it.
Right: the same scans through robot_perception.scan_filter.ScanFilter (the filter that ran on the car from 12-11, with
       its defaults) -> kept returns blue, removed returns orange, + the "robots" the same tracker makes from the
       filtered scan. Both trackers = robot_perception.tracking (cluster + Tracker) with the 12-10 Hunter line settings
       (max range 12 m, far_min_points 2, field gate 15.24 m, posts known). Car pose: TF odom->base_link (Event 3: map =
       odom). No IMU in the 12-10 bags, so the filter's ground ring comes from its scan fit alone (no instant tilt term).
Everything is the car's own code run on recorded data; the right panel was not on the car on 12-10.
"""
import argparse
import bisect
import glob
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_perception'))
from robot_perception.scan_filter import ScanFilter  # noqa: E402
from robot_perception.tracking import Tracker, cluster  # noqa: E402

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import imageio.v2 as imageio  # noqa: E402
import numpy as np  # noqa: E402
from mcap_ros2.reader import read_ros2_messages  # noqa: E402

BLUE, ORANGE, INK, INK2 = '#257de0', '#f47230', '#1f1f1f', '#6b6b6b'
VIEW, MAX_R, SELF_BOX = 7.0, 12.0, (-0.30, 0.22, -0.20, 0.20)
POSTS = json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())


def load(bag, t_from, t_to):
    path = glob.glob(bag + '/*.mcap')[0]
    t0 = None; scans, poses = [], []
    for m in read_ros2_messages(path, topics=['/scan', '/tf']):
        t = m.log_time_ns * 1e-9; t0 = t0 or t; rel = t - t0
        if rel < t_from - 3 or rel > t_to + .5:
            continue
        if m.channel.topic == '/scan':
            s = m.ros_msg
            scans.append((rel, s.header.stamp.sec + s.header.stamp.nanosec * 1e-9, s.angle_min, s.angle_increment, s.range_min, s.range_max, list(s.ranges)))
        else:
            for tr in m.ros_msg.transforms:
                if tr.child_frame_id == 'base_link' and tr.header.frame_id == 'odom':
                    p, q = tr.transform.translation, tr.transform.rotation
                    poses.append((rel, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    poses.sort()
    return scans, poses


def pose_at(poses, t):
    keys = [p[0] for p in poses]
    i = min(max(bisect.bisect_left(keys, t), 0), len(poses) - 1)
    return poses[i]


def track(tracker, stamp, ranges, amin, inc, rmin, pose):
    _, px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    pts, rs = [], []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < rmin or r > MAX_R:
            continue
        a = amin + i * inc
        bx, by = .14 - r * math.cos(a), r * math.sin(a)
        if SELF_BOX[0] <= bx <= SELF_BOX[1] and SELF_BOX[2] <= by <= SELF_BOX[3]:
            continue
        pts.append((px + c * bx - s * by, py + s * bx + c * by)); rs.append(r)
    tracks = tracker.update(stamp, cluster(pts, rs, inc, min_points=3, far_min_points=2, far_range=8.0))
    return [k for k in tracks if not k.get('known_post')]


def panel(ax, title, kept, removed, tracks, pose):
    ax.clear(); ax.set_xlim(-VIEW, VIEW); ax.set_ylim(-VIEW, VIEW); ax.set_aspect('equal')
    for rr in (2, 4, 6):
        ax.add_patch(plt.Circle((0, 0), rr, fill=False, color='#dddddd', lw=.8))
        ax.text(0, rr + .1, f'{rr} m', color='#aaaaaa', fontsize=8, ha='center')
    if kept:
        ax.scatter(*zip(*kept), s=6, color=BLUE, lw=0)
    if removed:
        ax.scatter(*zip(*removed), s=6, color=ORANGE, lw=0)
    _, px, py, yaw = pose
    c, s = math.cos(-yaw), math.sin(-yaw)
    n = 0
    for k in tracks:
        dx, dy = k['x'] - px, k['y'] - py
        bx, by = c * dx - s * dy, s * dx + c * dy
        if abs(bx) < VIEW and abs(by) < VIEW:
            n += 1; ax.add_patch(plt.Circle((-by, bx), .35, fill=False, color=INK, lw=1.6))
    ax.add_patch(plt.Rectangle((-.12, -.2), .24, .4, color=INK))
    ax.annotate('', xy=(0, .75), xytext=(0, .25), arrowprops=dict(arrowstyle='->', color=INK, lw=1.6))
    ax.set_xticks([]); ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.set_title(f'{title}\n"robots" the tracker sees: {n}', fontsize=12, color=INK, loc='left')
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag'); ap.add_argument('t_from', type=float); ap.add_argument('t_to', type=float); ap.add_argument('out')
    ap.add_argument('--fps', type=int, default=20)
    ap.add_argument('--title', default='LiDAR on grass: the same recorded scans, without and with the IMU-aided filter')
    ap.add_argument('--caption', default='')
    a = ap.parse_args()
    scans, poses = load(a.bag, a.t_from, a.t_to)
    filt = ScanFilter()
    tr_raw, tr_f = Tracker(posts=POSTS, field_half_m=15.24), Tracker(posts=POSTS, field_half_m=15.24)
    fig, (axl, axr) = plt.subplots(1, 2, figsize=(14.4, 8.1), dpi=100)
    fig.subplots_adjust(left=.02, right=.98, top=.80, bottom=.08, wspace=.05)
    counts = []
    with imageio.get_writer(a.out, fps=a.fps, codec='libx264', quality=7, macro_block_size=8) as w:
        for rel, stamp, amin, inc, rmin, rmax, ranges in scans:
            pose = pose_at(poses, rel)
            bear = []
            for i in range(len(ranges)):
                aa = amin + i * inc
                bear.append(math.atan2(math.sin(aa), -math.cos(aa)))   # base bearing of beam i (x = -cos, y = sin)
            fr, _stats = filt.filter(ranges, inc, rmin, rmax, yaw=pose[3], bearings=bear, tilt=None)
            raw_tracks = track(tr_raw, stamp, ranges, amin, inc, rmin, pose)
            f_tracks = track(tr_f, stamp, fr, amin, inc, rmin, pose)
            if rel < a.t_from or rel > a.t_to:
                continue
            raw_pts, kept, removed = [], [], []
            for i, r in enumerate(ranges):
                if not (math.isfinite(r) and r > .05):
                    continue
                aa = amin + i * inc
                bx, by = .14 - r * math.cos(aa), r * math.sin(aa)
                if abs(bx) > VIEW or abs(by) > VIEW:
                    continue
                raw_pts.append((-by, bx))
                (kept if (math.isfinite(fr[i]) and fr[i] > .05) else removed).append((-by, bx))
            n1 = panel(axl, 'Raw LiDAR scan (the Hunter chased these)', raw_pts, [], raw_tracks, pose)
            n2 = panel(axr, 'Same scan through the IMU-aided filter (orange = removed)', kept, removed, f_tracks, pose)
            counts.append((n1, n2))
            fig.suptitle(a.title, x=.02, ha='left', fontsize=15, color=INK, y=.97)
            txt = fig.text(.02, .905, f'{a.caption}   t = {rel - a.t_from:4.1f} s   (blue = LiDAR return kept, orange = removed as grass, '
                                      f'rings = tracked as a "robot")', fontsize=10, color=INK2)
            fig.canvas.draw(); w.append_data(np.asarray(fig.canvas.buffer_rgba())[..., :3]); txt.remove()
    n1 = sum(c[0] for c in counts) / max(1, len(counts)); n2 = sum(c[1] for c in counts) / max(1, len(counts))
    print(f'{len(counts)} frames; mean "robots" in view: raw {n1:.1f}, filtered {n2:.1f}')


if __name__ == '__main__':
    main()
