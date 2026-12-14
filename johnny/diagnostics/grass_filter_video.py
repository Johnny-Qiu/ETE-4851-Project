#!/usr/bin/env python3
"""Presentation video of the LiDAR grass problem and the IMU-aided scan filter, from recorded bags only.

    python johnny/diagnostics/grass_filter_video.py OUT.mp4 \
        --part "<bag dir>|<start s>|<end s>|<title>|<caption>" [--part ...] [--fps 20]

Each part plays one stretch of a recording (seconds from the bag start), car-centred with the car pointing up:
  blue dots   = LiDAR returns kept (the whole raw scan when the bag has no /scan_filtered)
  orange dots = returns the filter removed (/scan has them, /scan_filtered does not)
  rings       = what the tracker reported as robots at that moment (/perception/tracks, map frame)
Car pose: /odometry/filtered, else TF odom->base_link (Event 3: map = odom, start pose 0,0,0).
Laser -> base_link: johnny/config/lidar_mount.json (x 0.14 m, upside down, yaw pi) => x = 0.14 - r cos a, y = r sin a.
"""
import argparse
import bisect
import glob
import json
import math

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import imageio.v2 as imageio  # noqa: E402
from mcap_ros2.reader import read_ros2_messages  # noqa: E402

BLUE, ORANGE, INK, INK2 = '#257de0', '#f47230', '#1f1f1f', '#6b6b6b'
VIEW = 7.0


def load(bag, t_from, t_to):
    path = glob.glob(bag + '/*.mcap')[0]
    t0 = None; scans, filt, tracks, poses = [], [], [], []
    for m in read_ros2_messages(path, topics=['/scan', '/scan_filtered', '/perception/tracks', '/odometry/filtered', '/tf']):
        t = m.log_time_ns * 1e-9
        t0 = t0 or t
        rel = t - t0
        if rel < t_from - 2 or rel > t_to + .5:
            continue
        topic, msg = m.channel.topic, m.ros_msg
        if topic in ('/scan', '/scan_filtered'):
            (scans if topic == '/scan' else filt).append((rel, msg.angle_min, msg.angle_increment, list(msg.ranges)))
        elif topic == '/perception/tracks':
            try:
                tracks.append((rel, json.loads(msg.data).get('tracks', [])))
            except ValueError:
                pass
        elif topic == '/odometry/filtered':
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            poses.append((rel, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        elif topic == '/tf':
            for tr in msg.transforms:
                if tr.child_frame_id == 'base_link' and tr.header.frame_id == 'odom':
                    p, q = tr.transform.translation, tr.transform.rotation
                    poses.append((rel, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    poses.sort()
    return scans, filt, tracks, poses


def nearest(seq, t):
    keys = [s[0] for s in seq]
    i = bisect.bisect_left(keys, t)
    best = min((j for j in (i - 1, i) if 0 <= j < len(seq)), key=lambda j: abs(keys[j] - t), default=None)
    return seq[best] if best is not None else None


def to_base(r, a):
    return .14 - r * math.cos(a), r * math.sin(a)


def frames(bag, t_from, t_to, title, caption, fig, ax):
    scans, filt, tracks, poses = load(bag, t_from, t_to)
    for t, amin, inc, rng in scans:
        if t < t_from or t > t_to:
            continue
        f = nearest(filt, t) if filt else None
        kept_x, kept_y, rem_x, rem_y = [], [], [], []
        for i, r in enumerate(rng):
            if not (math.isfinite(r) and r > .05):
                continue
            bx, by = to_base(r, amin + i * inc)
            if abs(bx) > VIEW or abs(by) > VIEW:
                continue
            removed = False
            if f is not None and abs(f[0] - t) < .15 and i < len(f[3]):
                rf = f[3][i]
                removed = not (math.isfinite(rf) and rf > .05)
            (rem_x if removed else kept_x).append(-by); (rem_y if removed else kept_y).append(bx)
        ax.clear()
        ax.set_xlim(-VIEW, VIEW); ax.set_ylim(-VIEW, VIEW); ax.set_aspect('equal')
        for rr in (2, 4, 6):
            ax.add_patch(plt.Circle((0, 0), rr, fill=False, color='#dddddd', lw=.8))
            ax.text(0, rr + .1, f'{rr} m', color='#aaaaaa', fontsize=8, ha='center')
        ax.scatter(kept_x, kept_y, s=6, color=BLUE, lw=0, label='LiDAR return kept' if filt else 'LiDAR return (no filter)')
        if filt:
            ax.scatter(rem_x, rem_y, s=6, color=ORANGE, lw=0, label='Removed by the IMU-aided filter (grass)')
        pose = nearest(poses, t)
        tr = nearest(tracks, t)
        n_tr = 0
        if pose and tr and abs(tr[0] - t) < .3:
            _, px, py, yaw = pose
            c, s = math.cos(-yaw), math.sin(-yaw)
            for k in tr[1]:
                if k.get('known_post') or k.get('grey_block'):
                    continue
                dx, dy = k['x'] - px, k['y'] - py
                bx, by = c * dx - s * dy, s * dx + c * dy
                if abs(bx) < VIEW and abs(by) < VIEW:
                    n_tr += 1
                    ax.add_patch(plt.Circle((-by, bx), .35, fill=False, color=INK, lw=1.6))
        ax.plot([], [], marker='o', ms=9, mfc='none', mec=INK, lw=0, label='Tracked as a "robot"')
        ax.add_patch(plt.Rectangle((-.12, -.2), .24, .4, color=INK))
        ax.annotate('', xy=(0, .75), xytext=(0, .25), arrowprops=dict(arrowstyle='->', color=INK, lw=1.6))
        ax.set_xticks([]); ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_visible(False)
        ax.legend(loc='lower center', bbox_to_anchor=(.5, -.1), ncol=3, frameon=False, fontsize=9)
        fig.suptitle(title, x=.04, ha='left', fontsize=15, color=INK, y=.97)
        fig.text(.04, .905, f'{caption}   t = {t - t_from:4.1f} s   "robots" in view: {n_tr}', fontsize=10, color=INK2)
        fig.canvas.draw()
        img = fig.canvas.buffer_rgba()
        for txt in fig.texts[:]:
            txt.remove()
        yield img


def card(fig, ax, lines):
    ax.clear(); ax.axis('off')
    for i, (txt, size) in enumerate(lines):
        ax.text(.5, .62 - i * .12, txt, ha='center', va='center', fontsize=size, color=INK, transform=ax.transAxes)
    fig.suptitle('')
    fig.canvas.draw()
    return fig.canvas.buffer_rgba()


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--part', action='append', required=True); ap.add_argument('--fps', type=int, default=20)
    ap.add_argument('--intro', default='')
    a = ap.parse_args()
    fig, ax = plt.subplots(figsize=(8, 8.6), dpi=100)
    fig.subplots_adjust(left=.04, right=.96, top=.86, bottom=.08)
    with imageio.get_writer(a.out, fps=a.fps, codec='libx264', quality=7, macro_block_size=8) as w:
        if a.intro:
            img = card(fig, ax, [(l, 18 if i == 0 else 12) for i, l in enumerate(a.intro.split('|'))])
            for _ in range(a.fps * 3):
                w.append_data(memoryview(img).tobytes() and __import__('numpy').asarray(img))
        for part in a.part:
            bag, t_from, t_to, title, caption = part.split('|')
            img = card(fig, ax, [(title, 18), (caption, 12)])
            for _ in range(a.fps * 2):
                w.append_data(__import__('numpy').asarray(img))
            n = 0
            for img in frames(bag, float(t_from), float(t_to), title, caption, fig, ax):
                w.append_data(__import__('numpy').asarray(img)); n += 1
            print(f'{title}: {n} frames')
