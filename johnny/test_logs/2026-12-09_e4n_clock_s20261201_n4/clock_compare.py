"""clock_compare.py OLD_BATCH NEW_BATCH: per-run total time + per-state seconds (from result.json transitions), old vs new clock."""
import json, sys, collections, glob, os
def runs(d):
    out = {}
    for f in sorted(glob.glob(os.path.join(d, 'trader_*/result.json'))):
        r = json.load(open(f)); tr = r.get('transitions') or []
        end = r['referee'].get('elapsed_s') if isinstance(r.get('referee'), dict) else None
        end = end or (tr[-1]['elapsed_s'] if tr else 0)
        tot = collections.Counter(); trades = []
        for i, t in enumerate(tr):
            nxt = tr[i + 1]['elapsed_s'] if i + 1 < len(tr) else end
            tot[t['state']] += nxt - t['elapsed_s']
            if t['state'] == 'BEEP': trades.append(round(t['elapsed_s'], 1))
        out[os.path.basename(os.path.dirname(f))] = (r.get('success'), r.get('outcome'), end, tot, trades, r.get('drive_model'))
    return out
old, new = runs(sys.argv[1]), runs(sys.argv[2])
states = ['GO_TO_POST', 'STAGE_STOP', 'DOCK', 'BEEP', 'UNDOCK', 'UNDOCK_STOP', 'DEPART_TURN', 'DEPART_PULL', 'DEPART_ALIGN', 'EXIT']
print('run'.ljust(24), 'clock', 'pass', 'total', 'beeps at', sep=' | ')
for name in sorted(set(old) | set(new)):
    for tag, d in (('old', old), ('new', new)):
        if name in d:
            s, o, end, tot, beeps, dm = d[name]
            print(name.ljust(24), tag, s, f'{end:.1f}', beeps, ' '.join(f'{k}={tot[k]:.0f}' for k in states if tot[k]), sep=' | ')
for tag, d in (('old', old), ('new', new)):
    if d:
        tot = collections.Counter()
        for v in d.values(): tot.update(v[3])
        n = len(d); print(f'mean {tag}: total {sum(v[2] for v in d.values())/n:.1f} s;', ' '.join(f'{k}={tot[k]/n:.1f}' for k in states if tot[k]))
