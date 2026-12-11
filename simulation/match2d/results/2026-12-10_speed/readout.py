"""Paired readout of hunter.jsonl: python readout.py hunter.jsonl"""
import json, statistics as S, sys, collections
from math import comb
rows = [json.loads(l) for l in open(sys.argv[1])]
by = collections.defaultdict(dict)
for r in rows:
    by[(r['opp'], r['seed'])][r['arm']] = r

def sign_p(a, b):
    n = a + b
    if n == 0: return 1.
    k = min(a, b)
    return min(1., 2 * sum(comb(n, i) for i in range(k + 1)) / 2 ** n)

arms = ['h12', 'h16', 'h16g21']
print('opp           arm     n  tags  wins  t_first_shot(med)  t_end(med, wins)  hunter contacts/match  oob  other results')
for opp in dict.fromkeys(r['opp'] for r in rows):
    for a in arms:
        rs = [r for r in rows if r['opp'] == opp and r['arm'] == a]
        if not rs: continue
        ts = [r['t_shot'] for r in rs if r['t_shot'] is not None]
        te = [r['t_end'] for r in rs if r['win']]
        odd = collections.Counter(r['result'] for r in rs if r['result'] != 'hunter_wins_hit')
        print(f"{opp:12s} {a:7s} {len(rs):3d} {sum(r['tag'] for r in rs):4d} {sum(r['win'] for r in rs):5d}  "
              f"{S.median(ts) if ts else -1:8.1f}  {S.median(te) if te else -1:8.1f}  "
              f"{sum(r['contacts_hunter'] for r in rs) / len(rs):6.2f}  {sum(r['hunter_oob'] for r in rs)}  {dict(odd)}")
    for a in arms[1:]:
        g = l = 0; dt = []
        for (o, s), d in by.items():
            if o != opp or 'h12' not in d or a not in d: continue
            w0, w1 = d['h12']['win'], d[a]['win']
            g += w1 and not w0; l += w0 and not w1
            if w0 and w1: dt.append(d[a]['t_end'] - d['h12']['t_end'])
        print(f"   {a} vs h12: gained {g} lost {l} p={sign_p(g, l):.3f}; mean time change on both-won {S.mean(dt) if dt else 0:+.1f} s")
