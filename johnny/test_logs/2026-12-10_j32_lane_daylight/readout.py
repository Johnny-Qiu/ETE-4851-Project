import csv, glob, os, sys
def f(x):
    try: return float(x)
    except (TypeError, ValueError): return None
def fps(rows):
    if len(rows) < 2: return None
    new = sum(1 for a, b in zip(rows, rows[1:]) if a['f_off'] != b['f_off'] and b['f_off'] != '')
    return round(new / max(f(rows[-1]['t']) - f(rows[0]['t']), 1e-6), 1)
def zero_runs(rows):
    runs, start, prev = [], None, None
    for r in rows:
        z = f(r['f_conf']) in (None, 0.0)
        if z and start is None: start = f(r['t'])
        if not z and start is not None: runs.append((start, f(r['t']) - start)); start = None
    if start is not None: runs.append((start, f(rows[-1]['t']) - start))
    return runs
for path in sorted(glob.glob(sys.argv[1] + '/race_*.csv')):
    R = list(csv.DictReader(open(path))); name = os.path.basename(path)[14:-4]
    if path.endswith('_check.csv'):
        print(f'{name}: stationary check {f(R[-1]["t"]) - f(R[0]["t"]):.0f} s, front fps {fps(R)}, f_conf 0 share {sum(f(r["f_conf"]) in (None, 0.) for r in R) / len(R):.2f}')
        continue
    up = [r for r in R if r['race_state'] == 'UPHILL']
    seg = [r for r in up if f(r['odom_s_m']) is not None and 3 <= f(r['odom_s_m']) <= 11]
    if not seg: print(f'{name}: no UPHILL 3-11 m (odom max {max(f(r["odom_s_m"]) or 0 for r in R):.1f})'); continue
    zr = zero_runs(seg); ly = [abs(f(r['lane_y'])) for r in seg if f(r['lane_y']) is not None]
    pre = [r for r in up if f(r['odom_s_m']) is not None and f(r['odom_s_m']) < 3 and (f(r['v']) or 0) > .05]
    rej = int(seg[-1]['lane_rejected'] or 0) - int(seg[0]['lane_rejected'] or 0); acc = int(seg[-1]['lane_accepted'] or 0) - int(seg[0]['lane_accepted'] or 0)
    print(f'{name}: end {R[-1]["race_state"]:6s} 3-11 m in {f(seg[-1]["t"]) - f(seg[0]["t"]):4.1f} s | front fps {fps(seg)} (0-3 m {fps(pre)}) | '
          f'f_conf 0 {sum(d for _, d in zr):4.1f} s, longest {max((d for _, d in zr), default=0):.2f} s at t {max(zr, key=lambda x: x[1], default=(0, 0))[0]:.1f} | '
          f'max |lane_y| {max(ly) if ly else float("nan"):.3f} m | lane acc/rej {acc}/{rej}')
