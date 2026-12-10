"""C12: classify contacts in C10 native traffic heats from trace + scripted keyframes.
usage: python3 c12_contacts.py <trader run dir>..."""
import json, sys, math
def interp(kf, t):
    if t <= kf[0][0]: return kf[0][1:]
    for a, b in zip(kf, kf[1:]):
        if a[0] <= t <= b[0]:
            f = (t - a[0]) / max(b[0] - a[0], 1e-9)
            return [a[i] + (b[i] - a[i]) * f for i in (1, 2, 3)]
    return kf[-1][1:]
for d in sys.argv[1:]:
    t = json.load(open(d + '/trace.json')); r = json.load(open(d + '/result.json')); sc = r['scenario']
    c = t['contacts']; first = next((x for x in c if x['collision_steps'] > 0), None)
    print('==', d.split('/')[-2], d.split('/')[-1], 'end', t['match_end_t'], 'outcome', r.get('outcome'), 'coll', r.get('collision_steps'))
    if not first: continue
    tc = first['last_collision_time'] if first['last_collision_time'] > 0 else first['time']
    t0 = (r.get('referee') or {}).get('referee_start_s') or 0.; tr_ = tc - t0
    s = min(t['samples'], key=lambda p: abs(p['t'] - tc))
    tr = r.get('transitions') or []
    st = [x for x in tr if (x.get('t', x.get('time', 0)) if isinstance(x, dict) else x[0]) <= tc][-1:] if tr else []
    print(f" first contact t={tc:.2f} (referee {tr_:.2f})  us x={s['x']:.2f} y={s['y']:.2f} yaw={s['yaw']:.2f} v={s['v']:.2f} w={s['w']:.2f} state={st}")
    for o in sc.get('traders', []):
        kf = o['keyframes']; p = interp(kf, tr_); p0 = interp(kf, tr_ - .3)
        vx, vy = (p[0] - p0[0]) / .3, (p[1] - p0[1]) / .3
        dx, dy = s['x'] - p[0], s['y'] - p[1]
        close = -(vx * dx + vy * dy) / max(math.hypot(dx, dy), 1e-6)   # its speed toward us
        print(f"   {o['id']:8s} at ({p[0]:.2f},{p[1]:.2f},{p[2]:.2f}) dist {math.hypot(dx,dy):.2f} m  its speed {math.hypot(vx,vy):.2f} toward-us {close:.2f}  size {o.get('size', o.get('footprint'))}")


print('\n--- approach: 2.0 / 1.0 / 0.5 s before first contact')
for d in sys.argv[1:]:
    t = json.load(open(d + '/trace.json')); r = json.load(open(d + '/result.json')); sc = r['scenario']
    first = next((x for x in t['contacts'] if x['collision_steps'] > 0), None)
    if not first: continue
    tc = first['time']; t0 = (r.get('referee') or {}).get('referee_start_s') or 0.
    rv = next(o for o in sc['traders'] if o['id'] == 'rival')
    print(d.split('/')[-2][-11:], d.split('/')[-1][:9])
    for dt in (2., 1., .5):
        s = min(t['samples'], key=lambda p: abs(p['t'] - (tc - dt)))
        p = interp(rv['keyframes'], tc - dt - t0); p0 = interp(rv['keyframes'], tc - dt - t0 - .2)
        vx, vy = (p[0] - p0[0]) / .2, (p[1] - p0[1]) / .2
        dx, dy = s['x'] - p[0], s['y'] - p[1]; dist = math.hypot(dx, dy)
        rv_to = (vx * dx + vy * dy) / dist                  # rival closing speed toward us
        us_to = -(s['v'] * math.cos(s['yaw']) * dx + s['v'] * math.sin(s['yaw']) * dy) / dist   # our closing speed toward it
        print(f"   -{dt:.1f}s dist {dist:.2f}  our v {s['v']:+.2f} closing {us_to:+.2f}   rival speed {math.hypot(vx, vy):.2f} closing {rv_to:+.2f}")
