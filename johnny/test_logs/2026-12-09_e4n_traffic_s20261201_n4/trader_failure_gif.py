"""failure.gif for an E4N Trader traffic run: our recorded CoppeliaSim poses + the scripted traders' keyframes
(referee time) around the first contact. Same look as event3_friday_evidence.render_failure_clip.
Usage: python3 trader_failure_gif.py <run_dir> [seconds_before=10] [seconds_after=2]"""
import json, math, sys
from bisect import bisect_right
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path('/mnt/c/Users/jpgre/ETE-4851-Project')
HALF = 15.24
FPS = 8
run = Path(sys.argv[1]); before = float(sys.argv[2]) if len(sys.argv) > 2 else 10.; after = float(sys.argv[3]) if len(sys.argv) > 3 else 2.
trace = json.loads((run / 'trace.json').read_text()); sc = json.loads((run / 'scenario.json').read_text())
result = json.loads((run / 'result.json').read_text())
rs = next(r['referee_start_s'] for r in trace['referee'] if r.get('referee_start_s') is not None)
hit = next((c['time'] for c in trace['contacts'] if c.get('collision_steps', 0) > 0), trace['samples'][-1]['t'])
samples = trace['samples']; st = [s['t'] for s in samples]
refs = trace['referee']; rt = [r['elapsed_s'] for r in refs]
SIZE = (.341, .280)


def interp(kf, tt):
    if tt <= kf[0][0]: return kf[0]
    for a, b in zip(kf, kf[1:]):
        if a[0] <= tt <= b[0]:
            f = (tt - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0
            return [a[i] + (b[i] - a[i]) * f for i in range(len(a))]
    return kf[-1]


def pt(x, y): return 227 + 13.5 * x, 245 - 13.5 * y


def box(x, y, yaw, l, w):
    c, s = math.cos(yaw), math.sin(yaw)
    return [pt(x + c * a - s * b, y + s * a + c * b) for a, b in ((l / 2, w / 2), (-l / 2, w / 2), (-l / 2, -w / 2), (l / 2, -w / 2))]


base = Image.new('RGB', (732, 478), '#101b25'); d = ImageDraw.Draw(base)
f13, f19, f11 = (ImageFont.load_default(size=s) for s in (13, 19, 11))
d.rectangle((pt(-HALF, HALF), pt(HALF, -HALF)), fill='#263b37', outline='#889c91', width=2)
for c in sc.get('covers', []):
    d.polygon(box(c['x'], c['y'], c['yaw'], c['length_m'], c['width_m']), fill='#88939b', outline='#b4bfc5')
for p in json.loads((ROOT / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text()):
    x, y = p['center']; yaw = p['yaw']; dep, wid, pd, pw = p['depth_m'], p['width_m'], p['pocket_depth_m'], p['pocket_width_m']
    ww = (wid - pw) / 2
    for dx, dy, l, b in ((pd / 2, 0, dep - pd, wid), (0, (wid - ww) / 2, dep, ww), (0, -(wid - ww) / 2, dep, ww)):
        d.polygon(box(x + dx * math.cos(yaw) - dy * math.sin(yaw), y + dx * math.sin(yaw) + dy * math.cos(yaw), yaw, l, b), fill='#e3bb6e')
    d.text((pt(x, y)[0] + 7, pt(x, y)[1] - 11), p['id'], font=f11, fill='#e3bb6e')
d.text((20, 9), 'Event 4 Trader traffic failure replay', font=f19, fill='#f0f4f8')
d.text((20, 460), 'Recorded CoppeliaSim poses (ours) + scripted keyframes (others). Map frame.', font=f11, fill='#b8c8d6')
sb = 453
d.text((sb, 44), run.name[:32], font=f13, fill='#f0f4f8')
d.text((sb, 84), 'Our robot', font=f13, fill='#70ddff'); d.text((sb + 88, 84), 'Scripted traders', font=f13, fill='#ffae79')
d.text((sb, 199), 'Contact', font=f19, fill='#ffbf94')
d.text((sb, 230), f"outcome: {result.get('outcome')}"[:40], font=f13, fill='#d9e4ec')
d.text((sb, 248), f"collision steps: {result.get('collision_steps')}", font=f13, fill='#d9e4ec')
d.text((sb, 266), f"first contact at match {hit - rs:.2f} s", font=f13, fill='#d9e4ec')
trail = [pt(s['x'], s['y']) for s in samples]
frames = []
t0, t1 = max(rs, hit - before), min(st[-1], hit + after)
for i in range(int((t1 - t0) * FPS) + 1):
    t = t0 + i / FPS; fr = base.copy(); dr = ImageDraw.Draw(fr)
    k = bisect_right(st, t + 1e-6)
    if k > 1: dr.line(trail[:k], fill='#3b889e', width=2)
    if k:
        s = samples[k - 1]; dr.polygon(box(s['x'], s['y'], s['yaw'], *SIZE), outline='#70ddff', width=2)
    for tr in sc['traders']:
        kf = interp(tr['keyframes'], t - rs)
        dr.polygon(box(kf[1], kf[2], kf[3], *SIZE), outline='#ffae79', width=2)
        dr.text((pt(kf[1], kf[2])[0] + 6, pt(kf[1], kf[2])[1] + 4), tr['id'], font=f11, fill='#ffae79')
    j = bisect_right(rt, t - rs + 1e-6) - 1
    state = (refs[j].get('core') or {}).get('state') if j >= 0 else None
    dr.text((sb, 120), f'Match time  {t - rs:6.2f} s', font=f19, fill='#ffbf94' if t >= hit else '#f0f4f8')
    if state: dr.text((sb, 152), str(state), font=f13, fill='#b8c8d6')
    frames.append(fr.convert('P', palette=Image.Palette.ADAPTIVE, colors=48))
dur = [round(1000 / FPS)] * len(frames); dur[-1] += 1600
frames[0].save(run / 'failure.gif', format='GIF', save_all=True, append_images=frames[1:], duration=dur, loop=0)
print('wrote', run / 'failure.gif', len(frames), 'frames')
