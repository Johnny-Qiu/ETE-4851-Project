#!/usr/bin/env python3
"""Top-down field figure of one Event 3/4 run: where the car went, what it was doing, beeps/shots, the other robot.

    python johnny/diagnostics/heat_plot.py <game_go_*.jsonl> <out.png> [--title "..."] [--blocks ccw|cw|none]

Field: 100 x 100 ft (+-15.24 m) with the 50 ft inner square, centre lines and zone numbers; the 4 U posts (open side
toward the corners, config/event_posts.json); Event 3 cinder blocks (config/event_blocks.json, coin flip --blocks).
The path is coloured by what the strategy was doing (3 categories per role, reference palette slots 1-3 in order);
beeps/shots are numbered stars; grey dots = where the other robot ("Hunter" track of the Evader) was seen.
"""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
CFG = ROOT / 'ros2_ws/src/robot_navigation/config'
BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'   # dataviz reference palette, categorical slots 1-3 (light)
INK, INK2, FIELD = '#1f1f1f', '#6b6b6b', '#b8b8b8'
CATS = {
    'Event 3 Hunter': [('Searching', {'SEARCH', 'GUARD'}, BLUE), ('Chasing / shooting', {'INTERCEPT', 'REACQUIRE', 'SHOOT', 'SHOT_WAIT'}, ORANGE)],
    'Event 3 Evader': [('To the hiding spot', {'SCAN', 'DEPLOY', 'DEPLOY_ALIGN', 'DEPLOY_APPROACH', 'DEPLOY_SETTLE', 'DEPLOY_STOP'}, BLUE),
                       ('Fleeing to the safe zone', {'FLEE', 'FLEE_BACKOUT', 'FLEE_STALL', 'FLEE_POCKET_EXIT', 'DODGE'}, ORANGE)],
    'Event 4 Trader': [('Driving to a post', {'GO_TO_POST', 'REORDER', 'WAIT_POST', 'YIELD', 'STAGE_STOP', 'PERCEPTION_TIMEOUT', 'REALIGN'}, BLUE),
                       ('At a post (dock / beep / leave)', {'DOCK', 'DOCK_WAIT_PERCEPTION', 'BLIND_DOCK', 'BLIND_ABORT', 'BEEP', 'NEAR_BEEP',
                                                            'UNDOCK', 'UNDOCK_STOP', 'DEPART_TURN', 'DEPART_PULL', 'DEPART_ALIGN', 'DEPART_STOP',
                                                            'DEPART_CLEAR_STOP', 'ATTEMPTED'}, ORANGE),
                       ('Leaving the field', {'EXIT'}, AQUA)],
}


def role_of(states):
    s = set(states)
    if s & {'GO_TO_POST', 'DOCK', 'DOCK_WAIT_PERCEPTION', 'BLIND_DOCK', 'STAGE_STOP', 'UNDOCK', 'EXIT'}:
        return 'Event 4 Trader'
    if s & {'SCAN', 'DEPLOY', 'HIDE', 'FLEE', 'DEPLOY_SETTLE', 'DODGE'}:
        return 'Event 3 Evader'
    return 'Event 3 Hunter'


def field(ax, blocks):
    b, inner = 15.24, 7.62
    ax.plot([-b, b, b, -b, -b], [-b, -b, b, b, -b], color=INK, lw=1.6)
    ax.plot([-inner, inner, inner, -inner, -inner], [-inner, -inner, inner, inner, -inner], color=FIELD, lw=1, ls=(0, (4, 4)))
    ax.plot([-b, b], [0, 0], color=FIELD, lw=1); ax.plot([0, 0], [-b, b], color=FIELD, lw=1)
    for name, (x, y) in {'I': (1, 1), 'II': (-1, 1), 'III': (-1, -1), 'IV': (1, -1)}.items():
        ax.text(x * 13.6, y * 13.9, f'Zone {name}', color=INK2, fontsize=11, ha='center', va='center')
    for p in json.loads((CFG / 'event_posts.json').read_text()):
        cx, cy = p['center']; ux, uy = p['outward']; vx, vy = -uy, ux
        hw, hd = p['width_m'] / 2, p['depth_m'] / 2
        pt = lambda a, c: (cx + a * ux + c * vx, cy + a * uy + c * vy)   # noqa: E731
        u_shape = [pt(hd, -hw), pt(-hd, -hw), pt(-hd, hw), pt(hd, hw)]     # open at +outward (toward the corner)
        ax.plot(*zip(*u_shape), color=INK, lw=2.6, solid_capstyle='round')
        ax.text(cx - 1.7 * ux, cy - 1.7 * uy, p['id'].replace('_', ' '), color=INK2, fontsize=9, ha='center', va='center')
    if blocks:
        cfg = json.loads((CFG / 'event_blocks.json').read_text())
        L, W = cfg['block_size_m']['length'], cfg['block_size_m']['width']
        for k in cfg['layouts'][blocks]:
            c, s = math.cos(k['yaw_rad']), math.sin(k['yaw_rad'])
            cs = [(k['x'] + a * c - d * s, k['y'] + a * s + d * c) for a, d in ((-L / 2, -W / 2), (L / 2, -W / 2), (L / 2, W / 2), (-L / 2, W / 2), (-L / 2, -W / 2))]
            ax.fill(*zip(*cs), color=INK2, lw=0)


def plot(log, out, title, blocks):
    rows = [json.loads(l) for l in open(log, encoding='utf-8') if l.strip().startswith('{')]
    rows = [r for r in rows if r.get('game') and r.get('pose')]
    states = [r['game'].get('state') for r in rows]
    role = role_of(states)
    if blocks == 'auto':
        blocks = 'ccw' if role.startswith('Event 3') else None
    fig, ax = plt.subplots(figsize=(9, 9.6), dpi=160)
    field(ax, None if blocks in (None, 'none') else blocks)
    cats = CATS[role]
    # other robot sightings (grey, behind the path)
    seen = [r['game']['hunter_seen'] for r in rows if r['game'].get('hunter_seen')]
    if seen:
        ax.scatter([s[1] for s in seen], [s[2] for s in seen], s=9, color='#9a9a9a', zorder=2, label='Other robot (as the car saw it)')
    # path, one segment per sample, coloured by category; stationary states are not drawn as a line
    for (a, b) in zip(rows, rows[1:]):
        st = a['game'].get('state')
        col = next((c for _, members, c in cats if st in members), None)
        if col:
            ax.plot([a['pose'][0], b['pose'][0]], [a['pose'][1], b['pose'][1]], color=col, lw=2.2, solid_capstyle='round', zorder=3)
    used = {st for st in states}
    for name, members, col in cats:
        if used & members:   # legend only for what this run actually did
            ax.plot([], [], color=col, lw=2.6, label=name)
    p0, p1 = rows[0]['pose'], rows[-1]['pose']
    ax.scatter([p0[0]], [p0[1]], s=110, facecolor='white', edgecolor=INK, lw=2, zorder=5, label='Start')
    ax.annotate('', xy=(p0[0] + 1.6 * math.cos(p0[2]), p0[1] + 1.6 * math.sin(p0[2])), xytext=(p0[0], p0[1]),
                arrowprops=dict(arrowstyle='->', color=INK, lw=1.6), zorder=5)
    ax.scatter([p1[0]], [p1[1]], s=110, marker='s', color=INK, zorder=5, label=f'End ({states[-1]})')
    # hide spot (Evader), beeps / shots
    hide = next((r['pose'] for r in rows if r['game'].get('state') == 'HIDE'), None)
    if hide:
        ax.scatter([hide[0]], [hide[1]], s=160, marker='D', facecolor='white', edgecolor=ORANGE, lw=2, zorder=6, label='Hiding spot')
    n = 0
    for r in rows:
        for _b in r.get('beeps') or []:
            n += 1
            x, y = r['pose'][0], r['pose'][1]
            ax.scatter([x], [y], s=260, marker='*', color=INK, edgecolor='white', lw=1, zorder=7, label='Beep / shot' if n == 1 else None)
            ax.text(x + .45, y + .45, f'{n}  {r["t"]:.0f} s', color=INK, fontsize=9, zorder=8,
                    bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=.85))
    res = rows[-1]['game'].get('result') or ''
    ax.set_title(f'{title or Path(log).stem}\n{role}: {rows[-1]["t"]:.0f} s, ended {states[-1]} {res}'.rstrip(), fontsize=12, color=INK, loc='left')
    ax.set_xlim(-16.2, 16.2); ax.set_ylim(-16.2, 16.2); ax.set_aspect('equal')
    ax.set_xlabel('x (m, east)', color=INK2); ax.set_ylabel('y (m, north)', color=INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.07), ncol=3, frameon=False, fontsize=9)
    fig.savefig(out, facecolor='white', bbox_inches='tight', pad_inches=.25)
    plt.close(fig)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('log'); ap.add_argument('out'); ap.add_argument('--title', default=''); ap.add_argument('--blocks', default='auto')
    a = ap.parse_args()
    plot(a.log, a.out, a.title, None if a.blocks == 'none' else a.blocks)
