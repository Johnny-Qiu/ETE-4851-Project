"""Who ran into whom: rival position relative to our heading + both velocities just before contact."""
import json, math, sys
from pathlib import Path
d = Path(sys.argv[1]); t = json.loads((d / 'trace.json').read_text()); sc = json.loads((d / 'scenario.json').read_text())
tc = next(c['time'] for c in t['contacts'] if c.get('collision_steps', 0) > 0)
rs = next(r['referee_start_s'] for r in t['referee'] if r.get('referee_start_s') is not None)
def interp(kf, tt):
    if tt <= kf[0][0]: return kf[0]
    for a, b in zip(kf, kf[1:]):
        if a[0] <= tt <= b[0]:
            f = (tt - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0; return [a[i] + (b[i] - a[i]) * f for i in range(len(a))]
    return kf[-1]
for dt in (1.0, 0.5, 0.0):
    s = min(t['samples'], key=lambda q: abs(q['t'] - (tc - dt)))
    for tr in sc['traders']:
        k0 = interp(tr['keyframes'], s['t'] - rs - 0.1); k1 = interp(tr['keyframes'], s['t'] - rs + 0.1)
        vx, vy = (k1[1] - k0[1]) / 0.2, (k1[2] - k0[2]) / 0.2
        dx, dy = k1[1] - s['x'], k1[2] - s['y']; d_ = math.hypot(dx, dy)
        if d_ > 3: continue
        ahead = dx * math.cos(s['yaw']) + dy * math.sin(s['yaw']); side = -dx * math.sin(s['yaw']) + dy * math.cos(s['yaw'])
        rsp = math.hypot(vx, vy); rdir = math.degrees(math.remainder(math.atan2(vy, vx) - s['yaw'], 2 * math.pi)) if rsp > .02 else None
        print(f"{d.name[:9]} t-{dt}: ours v={s['v']:.2f}  {tr['id']} {d_:.2f} m away: ahead {ahead:+.2f} side {side:+.2f}, "
              f"its speed {rsp:.2f} m/s heading {rdir if rdir is None else round(rdir)} deg vs ours")
