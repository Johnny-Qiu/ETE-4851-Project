"""E4N per-run report: trades, back-wall beep gaps, contacts, restarts, time, DOCK speed. Usage: e4n_report.py <batch dir>"""
import json, math, sys, glob
from pathlib import Path
b = Path(sys.argv[1])
first = True
for d in sorted(glob.glob(str(b / 'trader_*'))):
    d = Path(d)
    if not (d / 'result.json').exists():
        print(d.name, 'no result yet'); continue
    r = json.loads((d / 'result.json').read_text())
    ref = r.get('referee') or {}
    beeps = [x for x in ref.get('beeps', []) if x.get('role') == 'trader']
    if first and beeps:
        print('beep keys:', sorted(beeps[0].keys())); first = False
    gaps = [x.get(k) for x in beeps for k in ('back_wall_gap_m', 'wall_gap_m', 'gap_m', 'back_gap_m', 'depth_gap_m') if k in x]
    trans = r.get('transitions', [])
    states = [t['state'] for t in trans]
    restarts = sum(1 for s in states if s in ('RESTART', 'ABORT', 'REORDER', 'PERCEPTION_WAIT', 'REALIGN'))
    # DOCK speed from the trace: mean |v| while in DOCK
    dock_v = []
    try:
        tr = json.loads((d / 'trace.json').read_text())
        rs = next((x['referee_start_s'] for x in tr['referee'] if x.get('referee_start_s') is not None), None)
        spans = [(a['elapsed_s'], c['elapsed_s']) for a, c in zip(trans, trans[1:]) if a['state'] == 'DOCK']
        for e0, e1 in spans:
            vs = [abs(q['v']) for q in tr['samples'] if rs is not None and rs + e0 + 1 <= q['t'] <= rs + e1 - 1]
            if vs: dock_v.append(sum(vs) / len(vs))
    except Exception as e:
        dock_v = [f'err {e}']
    # Back-wall gap at each valid beep: same formula as simulation_fixtures.oracle_tags (nose = Nav2 footprint 0.341/2)
    gaps = []
    try:
        posts = {p['id']: p for p in json.loads(Path('/mnt/c/Users/jpgre/ETE-4851-Project/ros2_ws/src/robot_navigation/config/event_posts.json').read_text())}
        for x in beeps:
            if not (x.get('valid') and x.get('completed')): continue
            q = min(tr['samples'], key=lambda s: abs(s['t'] - (rs + x['elapsed_s'])))
            p = posts[x['post']]; nx, ny = p['outward']; ox, oy = p['opening']
            bx, by = ox - nx * p['pocket_depth_m'], oy - ny * p['pocket_depth_m']
            facing = -(math.cos(q['yaw']) * nx + math.sin(q['yaw']) * ny)
            gaps.append(((q['x'] - bx) * nx + (q['y'] - by) * ny) / facing - 0.341 / 2)
    except Exception as e:
        gaps = [None]; print('gap err', e)
    print(f"{d.name}: success={r.get('success')} outcome={r.get('outcome')} trades={len([x for x in beeps if x.get('valid') and x.get('completed')])} "
          f"contacts={r.get('collision_steps')} time={r.get('time_used_s') and round(r['time_used_s'], 1)} "
          f"restart-like={restarts} {sorted(set(s for s in states if s in ('RESTART','ABORT','REORDER','PERCEPTION_WAIT','REALIGN')))} "
          f"beep_gaps={[round(g, 3) for g in gaps if g is not None]} dock_mean_speed={[round(v, 3) if isinstance(v, float) else v for v in dock_v]}")
