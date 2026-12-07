"""Run several Evader variants on the same bench matches; paired sign test vs the first.
usage (from simulation/match2d): python ../../johnny/test_logs/2026-12-07_evader_v10_tall/variants.py SEEDS FIRST OPP HEIGHT 'k=v;k=v' 'k=v' ...   (cameras on unless cameras=False)"""
import sys, collections, ast
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'simulation' / 'match2d'))
import evader_bench as eb
from scorecard import sign_test_p
import multiprocessing as mp

def parse(v):
    kw = {}
    for item in filter(None, v.split(';')):
        k, val = item.split('=', 1)
        try: kw[k] = ast.literal_eval(val)
        except Exception: kw[k] = val
    return kw

if __name__ == '__main__':
    seeds, first, opps, heights = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3].split(','), [h == 'tall' for h in sys.argv[4].split(',')]
    variants = [parse(v) for v in sys.argv[5:]]
    cams = True
    jobs = []
    for vi, v in enumerate(variants):
        v = dict(v); cams = v.pop('cameras', True); mk = {k[6:]: v.pop(k) for k in list(v) if k.startswith('match.')}
        for s in range(first, first + seeds):
            for o in opps:
                for t in heights:
                    kw = {}
                    for k, val in v.items():
                        scope, _, key = k.rpartition(':')
                        h = 'tall' if t else 'short'
                        if scope in ('', o, h, o + '/' + h):
                            kw[key] = val
                    jobs.append((s, o, t, kw, cams, mk))
    with mp.Pool() as p:
        rows = p.map(eb.one, jobs, chunksize=2)
    n = len(rows) // len(variants)
    groups = [rows[i * n:(i + 1) * n] for i in range(len(variants))]
    base = groups[0]
    for v, g in zip(sys.argv[5:], groups):
        w = sum(r['win'] for r in g); a = sum(r0['win'] and not r1['win'] for r0, r1 in zip(base, g)); b = sum(r1['win'] and not r0['win'] for r0, r1 in zip(base, g))
        c = collections.Counter(r['result'] for r in g if not r['win'])
        cells = ' '.join(f"{o[:3]}/{'T' if t else 'S'} {sum(r['win'] for r in g if r['opp']==o and r['tall']==t)}" for o in opps for t in heights)
        print(f"{w:4d}/{n} ({100*w/n:5.1f} %)  [{cells}]  vs first: -{a} +{b} p={sign_test_p(a, b):.3f}   {v}   losses {dict(c)}", flush=True)
