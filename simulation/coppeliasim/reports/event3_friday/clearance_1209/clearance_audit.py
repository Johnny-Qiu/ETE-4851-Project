"""Clearance audit of Friday-stack Evader CoppeliaSim runs (worker 55, 2026-12-09).

Per run: min distance from the car footprint (CAD costmap box +-0.1706 x +-0.1402 m about the traced pose) to each
block and post, split by Evader state (DEPLOY* / SCAN vs FLEE*), the speed at the closest point, the min distance
while |v| > 1.2 m/s, and the referee's contact episodes.
    python3 clearance_audit.py RUNS_ROOT DIR [DIR ...] > out.txt
"""
import json
import math
import os
import sys

HX, HY = 0.17062271547069827, 0.14024645193844365


def corners(x, y, yaw, L, W):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((L / 2, W / 2), (-L / 2, W / 2), (-L / 2, -W / 2), (L / 2, -W / 2))]


def seg_pt(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    L2 = ax * ax + ay * ay
    t = 0. if L2 == 0 else max(0., min(1., ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L2))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def overlap(P, Q):
    for poly in (P, Q):
        for i in range(4):
            a, b = poly[i], poly[(i + 1) % 4]
            n = (b[1] - a[1], a[0] - b[0])
            pp = [n[0] * p[0] + n[1] * p[1] for p in P]
            qq = [n[0] * q[0] + n[1] * q[1] for q in Q]
            if max(pp) < min(qq) or max(qq) < min(pp):
                return False
    return True


def dist(P, Q):
    if overlap(P, Q):
        return 0.
    return min(min(seg_pt(p, Q[i], Q[(i + 1) % 4]) for p in P for i in range(4)),
               min(seg_pt(q, P[i], P[(i + 1) % 4]) for q in Q for i in range(4)))


def phase(state):
    if not state:
        return None
    if state.startswith('FLEE'):
        return 'FLEE'
    if state.startswith('DEPLOY') or state == 'SCAN':
        return 'DEPLOY'
    return None


def audit(run_dir):
    sc = json.load(open(os.path.join(run_dir, 'scenario.json')))
    if sc.get('role') != 'evader':
        return None
    tr = json.load(open(os.path.join(run_dir, 'trace.json')))
    res = json.load(open(os.path.join(run_dir, 'result.json')))
    covers = [(c['x'], c['y'], c['yaw'], c['length_m'], c['width_m']) for c in sc.get('covers', [])]
    obs = [tuple(o[:5]) for o in (sc.get('opponent') or {}).get('obstacles', [])]
    boxes = [('block', b) for b in covers] + [('post', o) for o in obs
                                               if all(math.hypot(o[0] - c[0], o[1] - c[1]) > .05 for c in covers)]
    boxes = [(k, b, corners(*b)) for k, b in boxes]
    # Evader state timeline in sim time: referee_start_s + elapsed_s
    tl = []
    for r in tr.get('referee', []):
        core = r.get('core') or {}
        if r.get('referee_start_s') is not None and core.get('state'):
            tl.append((r['referee_start_s'] + r['elapsed_s'], core['state']))
    tl.sort()
    out = {k: dict(min=(math.inf, None, None, None), fast=(math.inf, None, None, None)) for k in ('DEPLOY', 'FLEE')}
    j, state = 0, None
    for s in tr['samples']:
        while j < len(tl) and tl[j][0] <= s['t'] + 1e-9:
            state = tl[j][1]
            j += 1
        ph = phase(state)
        if ph is None:
            continue
        car = corners(s['x'], s['y'], s['yaw'], 2 * HX, 2 * HY)
        for kind, b, Q in boxes:
            if math.hypot(s['x'] - b[0], s['y'] - b[1]) > 2.:
                continue
            d = dist(car, Q)
            rec = (d, round(s['t'], 2), round(abs(s['v']), 2), f'{kind}({b[0]:.1f},{b[1]:.1f})')
            if d < out[ph]['min'][0]:
                out[ph]['min'] = rec
            if abs(s['v']) > 1.2 and d < out[ph]['fast'][0]:
                out[ph]['fast'] = rec
    a = res.get('audit') or {}
    cont = []
    ref = [(r['elapsed_s'], (r.get('core') or {}).get('state')) for r in tr.get('referee', [])
           if r.get('referee_start_s') is not None and (r.get('core') or {}).get('state')]
    for e in a.get('contact_episodes') or []:
        st = None
        for el, ss in ref:
            if el <= e['start_s']:
                st = ss
        cont.append(f"{e['kind']}@{e['start_s']:.1f}s {st} rev={e.get('reversing')}")
    return dict(result=res.get('result') or a.get('referee_result'), controller=res.get('controller'), profile=res.get('evader_profile'),
                seed=res.get('seed'), opp=res.get('opponent_kind'), h=res.get('opponent_height_m'),
                rev=(res.get('source_revision') or '')[:7], out=out, contacts=cont, stuck=bool(a.get('stuck_over_5_s')),
                n_tl=len(tl))


def fmt(rec):
    d, t, v, what = rec
    return '   -    ' if d == math.inf else f'{d:5.2f} m @{t:5.1f}s v{v:4.2f} {what}'


def main():
    root = sys.argv[1]
    for name in sys.argv[2:]:
        base = os.path.join(root, name)
        for run in sorted(os.listdir(base)):
            rd = os.path.join(base, run)
            if not os.path.isfile(os.path.join(rd, 'trace.json')) or not os.path.isfile(os.path.join(rd, 'scenario.json')):
                continue
            try:
                r = audit(rd)
            except Exception as exc:   # noqa: BLE001
                print(f'{name}/{run}: ERROR {exc!r}')
                continue
            if r is None:
                continue
            o = r['out']
            print(f"{name:34s} {run:44s} {str(r['result']):24s} | DEPLOY min {fmt(o['DEPLOY']['min'])} | fast {fmt(o['DEPLOY']['fast'])} "
                  f"| FLEE min {fmt(o['FLEE']['min'])} | fast {fmt(o['FLEE']['fast'])} | contacts {r['contacts'] or '-'}"
                  f"{' STUCK' if r['stuck'] else ''} rev {r['rev']} tl {r['n_tl']}")


if __name__ == '__main__':
    main()
