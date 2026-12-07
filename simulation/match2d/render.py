"""Render one Event 3 head-to-head match to a short sped-up video (mp4, or gif by extension).

    python simulation/match2d/render.py --seed 0 --out event3_seed0.mp4 --seconds 10

Left: whole field to scale. Right: zoom that follows the two cars, with state-machine states and shots.
Deployment (0:00-1:00) plays faster than the hunt so the whole match fits in --seconds.
"""
import argparse
import math

import imageio.v2 as imageio
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Polygon, Rectangle  # noqa: E402
import numpy as np  # noqa: E402

from match2d import BOUND, SHOT_RANGE, Match, MatchConfig, corners  # noqa: E402

H_COL, E_COL = '#d62728', '#1f77b4'


def box_poly(b):
    return corners((b[0], b[1], b[2]), b[3], b[4])


def schedule(t_end, spawn, seconds, fps, hold=1.0):
    """Sim times to draw: deployment gets ~30 % of the clip, the hunt the rest, then a short hold."""
    n_total = int(seconds * fps)
    n_hold = int(hold * fps)
    n_dep = int(0.3 * (n_total - n_hold))
    n_hunt = n_total - n_hold - n_dep
    return list(np.linspace(0, spawn, n_dep, endpoint=False)) + list(np.linspace(spawn, t_end, n_hunt)) + \
        [t_end] * n_hold


def draw_static(ax, m):
    ax.add_patch(Rectangle((-BOUND, -BOUND), 2 * BOUND, 2 * BOUND, fc='#e9f3e1', ec='k', lw=1.5))
    ax.plot([-BOUND, BOUND], [0, 0], color='k', lw=0.8, ls='--')
    ax.plot([0, 0], [-BOUND, BOUND], color='k', lw=0.8, ls='--')
    for p in m.posts:
        ax.add_patch(Polygon(box_poly(p), fc='#8c564b', ec='k'))
    for b in m.blocks:
        ax.add_patch(Polygon(box_poly(b), fc='#7f7f7f', ec='k'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--blocks', type=int, default=3)
    ap.add_argument('--out', default='event3_match.mp4')
    ap.add_argument('--seconds', type=float, default=10.)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--hunter', default='tour', help="search style; 'spiral' = hunter.py as event_node.py runs it")
    ap.add_argument('--hunter-sees-blocks', action='store_true', help='as hunter_bench.py')
    ap.add_argument('--variant', default=None, help="a hunter_bench.py variant, e.g. 'shadow@search_max_radius=5'")
    ap.add_argument('--opponent', default='ours', choices=('ours', 'diff', 'diff_post'))
    ap.add_argument('--lidar', type=float, default=10.)
    ap.add_argument('--sensing', default='scan', choices=('scan', 'points'))
    a = ap.parse_args()

    factory = None
    if a.variant:
        from hunter_bench import hunter_kwargs
        from robot_navigation import hunter as H
        base, _, attrs = a.variant.partition('@')
        sets = {k: float(v) for k, v in (q.split('=') for q in attrs.split(',') if q)}

        def factory(car):
            h = H.Hunter(**hunter_kwargs(base), length=car.length, width=car.width)
            for k, v in sets.items():
                setattr(h, k, v)
            return h
    m = Match(MatchConfig(seed=a.seed, n_blocks=a.blocks, hunter_style=a.hunter, lidar_range=a.lidar,
                          hunter_sees_blocks=a.hunter_sees_blocks, evader_model=a.opponent, sensing=a.sensing),
              hunter_factory=factory)
    # What the Hunter senses, every 0.2 s: its LiDAR returns and the cells its search map still has as unknown.
    sensed = {}
    while m.result is None:
        m.step()
        k = len(m.frames) - 1
        if m.hunter.active and k % 4 == 0:
            tr = m.trackers['hunter']
            smap = getattr(m.hunter_sm, 'map', None)
            sensed[k] = (list(getattr(tr, 'points', [])),
                         [(smap.cells[c], smap.weight[c]) for c in smap.unseen] if smap is not None else [])
    m.log(f'RESULT {m.result}')
    result = m.result
    frames = m.frames
    dt = m.cfg.dt
    times = schedule(frames[-1].t, m.cfg.hunter_spawn_s, a.seconds, a.fps)
    hx, hy = m.evader_sm.home
    safe = (-hx, -hy)  # diagonally opposite zone the Evader must reach

    fig = plt.figure(figsize=(19.2, 10.8), dpi=100)
    axf = fig.add_axes([0.02, 0.05, 0.47, 0.84])
    axz = fig.add_axes([0.555, 0.05, 0.40, 0.75])
    for ax in (axf, axz):
        ax.set_aspect('equal')
        ax.set_xticks([]); ax.set_yticks([])
    draw_static(axf, m); draw_static(axz, m)
    for ax in (axf, axz):  # Evader's escape target zone
        ax.add_patch(Rectangle((min(0, safe[0] * BOUND), min(0, safe[1] * BOUND)), BOUND, BOUND,
                               fc='#1f77b4', alpha=0.07, zorder=0))
    axf.set_xlim(-BOUND - 0.5, BOUND + 0.5); axf.set_ylim(-BOUND - 0.5, BOUND + 0.5)
    axf.text(safe[0] * BOUND * 0.3, safe[1] * BOUND * 0.3, "Evader's\nsafe zone", ha='center', va='center',
             color=E_COL, alpha=0.5, fontsize=14)
    fig.text(0.02, 0.95, 'Event 3 Search & Destroy: Hunter vs Evader (2D sim, real state machines)',
             fontsize=22, weight='bold')
    title = fig.text(0.02, 0.91, '', fontsize=16)
    if sensed:
        fig.text(0.02, 0.015, 'dots: Hunter LiDAR returns (red = on the Evader)    orange: what the Hunter has not seen yet '
                 '(dark = hidden from the centre by cover)', fontsize=13, color='#444444')
    status = fig.text(0.52, 0.91, '', fontsize=16, family='monospace')
    banner = fig.text(0.5, 0.1, '', fontsize=44, weight='bold', ha='center', va='center',
                      bbox=dict(fc='white', ec='k', alpha=0.9), visible=False)

    dyn = []
    writer = imageio.get_writer(a.out, fps=a.fps, **({'macro_block_size': 1} if a.out.endswith('.mp4') else {}))
    for t in times:
        i = min(len(frames) - 1, int(round(t / dt)))
        f = frames[i]
        for art in dyn:
            art.remove()
        dyn = []
        snap = sensed.get(i - i % 4)
        if snap is not None:
            pts, unseen = snap
            if unseen:
                heavy = [p for p, w in unseen if w > 1]
                light = [p for p, w in unseen if w <= 1]
                for group, alpha in ((light, 0.12), (heavy, 0.45)):
                    if group:
                        dyn.append(axf.scatter([p[0] for p in group], [p[1] for p in group], s=9, marker='s',
                                               c='#ff7f0e', alpha=alpha, lw=0, zorder=1))
            for ax, size in ((axf, 6), (axz, 18)):
                if pts:
                    dyn.append(ax.scatter([p[0] for p in pts], [p[1] for p in pts], s=size,
                                          c=['#d62728' if p[2] == 'car' else '#222222' for p in pts], zorder=9, lw=0))
        for ax, scale in ((axf, 1.0), (axz, 1.0)):
            for pose, col, name, trail_key in ((f.evader, E_COL, 'E', 'evader'), (f.hunter, H_COL, 'H', 'hunter')):
                if pose is None:
                    continue
                pts = [getattr(fr, trail_key) for fr in frames[max(0, i - 600):i + 1:4] if getattr(fr, trail_key)]
                if len(pts) > 1:
                    dyn += ax.plot([p[0] for p in pts], [p[1] for p in pts], color=col, lw=1.5, alpha=0.6)
                car = m.cfg.hunter if name == 'H' else m.cfg.evader
                dyn.append(ax.add_patch(Polygon(corners(pose, car.length, car.width), fc=col, ec='k', zorder=5)))
                nose = (pose[0] + 0.3 * math.cos(pose[2]), pose[1] + 0.3 * math.sin(pose[2]))
                dyn += ax.plot([pose[0], nose[0]], [pose[1], nose[1]], color='k', lw=2, zorder=6)
                if ax is axf:
                    dyn.append(ax.add_patch(Circle(pose[:2], 0.7, fc='none', ec=col, lw=2.5, zorder=4)))
                    dyn.append(ax.text(pose[0] + 0.9, pose[1] + 0.9, name, color=col, fontsize=16, weight='bold'))
            if f.hunter and ax is axz:
                dyn.append(ax.add_patch(Circle(f.evader[:2], SHOT_RANGE + 0.2, fc='none', ec=H_COL, ls=':',
                                               lw=1.5, zorder=3)))
            for g, col in ((f.evader_goal, E_COL), (f.hunter_goal, H_COL)):
                if g is not None:
                    dyn += ax.plot([g[0]], [g[1]], marker='x', color=col, ms=12, mew=3, zorder=7)
        for st, gap, los, valid in m.shots:
            if st <= t:
                k = min(len(frames) - 1, int(round(st / dt)))
                hp = frames[k].hunter
                dyn += axz.plot([hp[0]], [hp[1]], marker='*', color='orange' if not valid else 'gold',
                                ms=30, mec='k', zorder=8)
        # zoom window follows the cars
        cs = [f.evader] + ([f.hunter] if f.hunter else [])
        cx, cy = np.mean([c[0] for c in cs]), np.mean([c[1] for c in cs])
        span = max(3.0, max(abs(c[0] - cx) for c in cs) + 1.5, max(abs(c[1] - cy) for c in cs) + 1.5)
        axz.set_xlim(cx - span, cx + span); axz.set_ylim(cy - span, cy + span)
        speed = (times[1] - times[0]) * a.fps if t < m.cfg.hunter_spawn_s else \
            (times[-int(a.fps) - 1] - m.cfg.hunter_spawn_s) / max(1e-6, (len(times) - int(a.fps) - 1 -
                                                                       int(0.3 * (len(times) - a.fps)))) * a.fps
        mm, ss = divmod(f.t, 60)
        title.set_text(f'match clock {int(mm)}:{ss:04.1f} / 3:00     playback ~{speed:.0f}x     seed {a.seed}')
        shots = sum(1 for s in m.shots if s[0] <= t)
        status.set_text(f'EVADER  {f.evader_state:16s} sees hunter: {"yes" if f.evader_sees else "no"}\n'
                        f'HUNTER  {f.hunter_state:16s} sees evader: {"yes" if f.hunter_sees else "no"}'
                        f'   shots {shots}/3')
        status.set_y(0.84)
        if t >= frames[-1].t:
            banner.set_text({'hunter_wins_hit': 'HUNTER WINS: valid shot',
                             'evader_wins_extracted': 'EVADER WINS: reached safe zone',
                             'hunter_wins_timeout': 'HUNTER WINS: time out'}.get(result, result))
            banner.set_visible(True)
        fig.canvas.draw()
        img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
        writer.append_data(img)
    writer.close()
    print(f'{a.out}: result {result} at {frames[-1].t:.1f} s, {len(times)} frames')


if __name__ == '__main__':
    main()
