"""R1 summary: per arm, traffic (80) and no traffic (40): beep stop-gap median/min, docks < 0.035, 4 trades by 180 s,
struck runs, median time; plus paired sign tests vs h1 on 4-by-180 and struck."""
import json, math, statistics as st, sys
rows = json.load(open(sys.argv[1]))
arms = sorted({r['mode'] for r in rows})
def by180(r): return sum(b['t'] <= 180 for b in r['beeps']) >= 4
def sign_p(a, b):
    x = sum(p and not q for p, q in zip(a, b)); y = sum(q and not p for p, q in zip(a, b)); n = x + y
    return (1.0 if n == 0 else min(1., 2 * sum(math.comb(n, i) for i in range(min(x, y) + 1)) / 2 ** n)), x, y
print('| Arm | Traffic | Stop gap median / min (m) | Docks < 0.035 m | 4 trades (end) | 4 trades by 180 s | Struck runs | Median time | Pass |')
print('|---|---|---|---|---|---|---|---|---|')
base = {tr: {r['seed']: r for r in rows if r['mode'] == 'h1_fri15' and r['traffic'] == tr} for tr in (True, False)}
for m in arms:
    for tr in (True, False):
        rs = sorted((r for r in rows if r['mode'] == m and r['traffic'] == tr), key=lambda r: r['seed'])
        if not rs: continue
        g = sorted(x['min'] for r in rs for x in r['beeps'])
        b180 = sum(by180(r) for r in rs); struck = sum((r['struck_steps'] or 0) > 0 for r in rs); low = sum(x < .035 for x in g)
        ok = '' if not tr else ('PASS' if low == 0 and b180 >= 70 else 'fail')
        print(f"| {m} | {'yes' if tr else 'no'} ({len(rs)}) | {g[len(g)//2]:.3f} / {g[0]:.3f} | {low} of {len(g)} | {sum(r['trades'] >= 4 for r in rs)} | {b180} | {struck} | {st.median(r['time_s'] for r in rs):.0f} s | {ok} |")
print()
for m in arms:
    if m == 'h1_fri15': continue
    for tr in (True,):
        rs = {r['seed']: r for r in rows if r['mode'] == m and r['traffic'] == tr}
        seeds = sorted(set(rs) & set(base[tr]))
        a = [by180(rs[s]) for s in seeds]; b = [by180(base[tr][s]) for s in seeds]
        sa = [(rs[s]['struck_steps'] or 0) > 0 for s in seeds]; sb = [(base[tr][s]['struck_steps'] or 0) > 0 for s in seeds]
        print(m, 'vs h1 traffic: by180 p=%.4f (+%d/-%d)' % sign_p(a, b), ' struck-run p=%.4f (more %d / fewer %d)' % sign_p(sa, sb),
              ' dock contacts runs', sum(rs[s]['dock_contacts'] > 0 for s in seeds), ' slow min gap to rival', min((rs[s]['slow_min_gap'] for s in seeds if rs[s]['slow_min_gap'] is not None), default=None))
