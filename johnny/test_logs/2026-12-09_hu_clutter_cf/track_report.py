"""Per-run tracker coverage of the scripted Evader in an Event 3 Friday batch (trace.json): when a track within 0.8 m of the
opponent existed, when it first/last did, the longest gap, and how far the opponent was from the nearest block at each gap
start. Usage: python3 track_report.py /opt/agv-lyrical/runs/event3_friday_<OUT> [> report.txt]"""
import json, math, sys
from pathlib import Path

def run(d):
    t = json.loads((d / 'trace.json').read_text())
    sc = json.loads((d / 'scenario.json').read_text())
    res = json.loads((d / 'result.json').read_text())
    opp = [(o['t'], o['x'], o['y']) for o in t['opponent']]
    blocks = [(c['x'], c['y']) for c in sc.get('covers', [])]
    def at(ts):
        return min(opp, key=lambda o: abs(o[0] - ts)) if opp else None
    seen = []
    for m in t['tracker']:
        o = at(m['stamp'])
        if o is None or abs(o[0] - m['stamp']) > .3:
            continue
        ok = any(math.hypot(tr.get('x', 1e9) - o[1], tr.get('y', 1e9) - o[2]) < .8 for tr in m['tracks'])
        seen.append((m['stamp'], ok, o[1], o[2]))
    gaps, start = [], None
    for s, ok, x, y in seen:
        if not ok and start is None:
            start = (s, x, y)
        if ok and start is not None:
            gaps.append((start[0], s, start[1], start[2]))
            start = None
    if start:
        gaps.append((start[0], seen[-1][0], start[1], start[2]))
    near = lambda x, y: min((math.hypot(x - bx, y - by) for bx, by in blocks), default=math.inf)
    first = next((s for s, ok, *_ in seen if ok), None)
    big = sorted(gaps, key=lambda g: g[1] - g[0], reverse=True)[:3]
    return dict(run=d.name, result=res.get('result'), first_track_s=first, tracked_frac=round(sum(ok for _, ok, *_ in seen) / max(1, len(seen)), 2),
                n_frames=len(seen), longest_gaps=[(round(a, 1), round(b - a, 1), round(near(x, y), 2)) for a, b, x, y in big],
                end_s=round(t['match_end_t'], 1), referee_first_discovery=(t['referee'][-1] or {}).get('first_discovery_s'))

if __name__ == '__main__':
    for d in sorted(Path(sys.argv[1]).iterdir()):
        if (d / 'trace.json').exists():
            print(json.dumps(run(d)))
