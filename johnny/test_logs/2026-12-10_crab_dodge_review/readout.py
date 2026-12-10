"""O9 gate readout: off (fri) vs crab arm, paired by seed. Do-no-harm = seeds outside the head-on gain list."""
import json, sys, pathlib
HERE = pathlib.Path(__file__).resolve().parent
rows = [json.loads(l) for l in open(sys.argv[1])]
crab = sys.argv[2] if len(sys.argv) > 2 else 'fri_crab'
off = sys.argv[3] if len(sys.argv) > 3 else 'fri'
g = json.loads((HERE / 'src/simulation/trader2d/seed_lists/goto_struck_fri_2026-12-09.json').read_text())
gain = set(g['classes']['3_crossing_or_head_on']['seeds'])
by = {}
for r in rows:
    by.setdefault(r['arm'], {})[r['seed']] = r
seeds = sorted(set(by[off]) & set(by.get(crab, {})))
def stats(arm, keep):
    rs = [by[arm][s] for s in seeds if keep(s)]
    return dict(n=len(rs), routed=sum(r['routed_contact_steps'] > 0 for r in rs), struck=sum(r['struck_steps'] > 0 for r in rs),
                trades=sum(r['trades'] for r in rs), full=sum(r['trades'] == 4 and r['exited'] for r in rs),
                timeouts=sum(not r['exited'] for r in rs), dodged=sum(r.get('passing_steps', 0) > 0 for r in rs),
                med=sorted(r['time_s'] for r in rs)[len(rs) // 2] if rs else None)
print('arm', crab, 'paired seeds', len(seeds), 'gain seeds here', len(gain & set(seeds)))
for name, keep in (('ALL', lambda s: True), ('DO-NO-HARM', lambda s: s not in gain), ('GAIN', lambda s: s in gain)):
    a, b = stats(off, keep), stats(crab, keep)
    print(f'{name:11s} off {a}\n{"":11s} crab {b}')
dnh = [s for s in seeds if s not in gain]
A, B = stats(off, lambda s: s not in gain), stats(crab, lambda s: s not in gain)
T, U = stats(off, lambda s: True), stats(crab, lambda s: True)
ok = B['routed'] <= A['routed'] and B['struck'] <= A['struck'] and U['trades'] >= T['trades'] and U['timeouts'] == 0
print('changed seeds (routed/struck off->crab):', [(s, by[off][s]['routed_contact_steps'], by[crab][s]['routed_contact_steps'],
      by[off][s]['struck_steps'], by[crab][s]['struck_steps']) for s in seeds
      if (by[off][s]['routed_contact_steps'] > 0) != (by[crab][s]['routed_contact_steps'] > 0) or (by[off][s]['struck_steps'] > 0) != (by[crab][s]['struck_steps'] > 0)])
strip = lambda r: {k: v for k, v in r.items() if not k.startswith('pass') and k not in ('arm', 'unpredictable')}
bad = [s for s in seeds if by[crab][s].get('passing_steps', 0) == 0 and strip(by[off][s]) != strip(by[crab][s])]
print('pairing: no-dodge seeds that differ from off:', bad)
print('GATE', 'PASS' if ok else 'FAIL')
