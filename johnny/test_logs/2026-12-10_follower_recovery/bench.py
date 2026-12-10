"""Follower recovery after a reflex stop in front of a still object (planner 09:40; reginald: seed 103 sat 333 s).
trader2d realcar fri_real (Friday stack + df6da15 realism: tracker noise 2.5 cm, 30 % of rival legs stop half way)
+ TRADER_WAIT_CLEAR=3.0 + TRADER_BLOCKED_CLOSE=0.1, traffic, physical blocks NOT told to the Trader (Friday card default).
Arms: line (blocked recoveries off, as on the car) / detour (follower blocked_detour_s 2.0) / backup (blocked_backup_s 3.0).
Layouts: proposal and proposal@in2 (every block 2 m nearer the centre). Stall = car still > 15 s outside WAIT_POST.
    python bench.py --workers 4 [--seeds 0-39,100-139] [--layouts proposal,proposal@in2] [--tag _x]
"""
import argparse, collections, json, math, multiprocessing as mp, os, statistics, sys
from dataclasses import replace
from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'simulation' / 'trader2d'))
import realcar  # noqa: E402
from trader2d import TraderConfig  # noqa: E402

HEAT_S = 180.
STALL_S = 15.
ENV = {'TRADER_WAIT_CLEAR': '3.0', 'TRADER_BLOCKED_CLOSE': '0.1'}
ARMS = {'line': None, 'detour': {'blocked_detour_s': 2.0}, 'backup': {'blocked_backup_s': 3.0}}


def job(a):
    arm, layout, seed = a
    for k in [k for k in os.environ if k.startswith('TRADER_')]:
        os.environ.pop(k)
    os.environ.update(ENV)
    mode = realcar.MODES['fri_real'] if ARMS[arm] is None else replace(realcar.MODES['fri_real'], follower=ARMS[arm])
    run = realcar.RealCarRun(TraderConfig(seed=seed, blocks=layout, traffic=True, tell_trader_blocks=False), mode)
    s = run.run()
    stalls = [x for x in run.stalls if x[2] != 'WAIT_POST']
    beeps = [t for t, st, _ in run.transitions if st == 'BEEP']
    out = {k: s.get(k) for k in ('seed', 'result', 'exited', 'time_s', 'trades', 'contact_steps', 'routed_contact_steps',
                                 'struck_steps', 'contacts', 'restarts', 'out_of_bounds')}
    out.update(arm=arm, layout=layout, stalls=[x for x in stalls if x[1] > STALL_S],
               longest_stall=max((x[1] for x in stalls), default=0.),
               wait_post_still=round(sum(x[1] for x in run.stalls if x[2] == 'WAIT_POST'), 1),
               fourth_beep=beeps[3] if len(beeps) >= 4 else None)
    return out


def sign_p(a, b):
    x = sum(p and not q for p, q in zip(a, b)); y = sum(q and not p for p, q in zip(a, b)); n = x + y
    return (1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, i) for i in range(min(x, y) + 1)) / 2 ** n)), x, y


def parse(s):
    out = []
    for part in s.split(','):
        lo, _, hi = part.partition('-')
        out += list(range(int(lo), int(hi or lo) + 1))
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--seeds', default='0-39,100-139')
    ap.add_argument('--layouts', default='proposal,proposal@in2')
    ap.add_argument('--arms', default='line,detour,backup')
    ap.add_argument('--tag', default='')
    a = ap.parse_args()
    arms, layouts = a.arms.split(','), a.layouts.split(',')
    jobs = [(arm, lay, s) for lay in layouts for s in parse(a.seeds) for arm in arms]
    with mp.Pool(a.workers) as pool:
        rows = pool.map(job, jobs, chunksize=1)
    (HERE / f'results{a.tag}.json').write_text(json.dumps(rows, default=list, indent=1))
    L = [f"fri_real + {ENV}, traffic, blocks not told, seeds {a.seeds}; stall = still > {STALL_S:.0f} s outside WAIT_POST; "
         f"p = sign test vs {arms[0]} (paired by seed)"]
    for lay in layouts:
        by = {n: sorted((r for r in rows if r['arm'] == n and r['layout'] == lay), key=lambda r: r['seed']) for n in arms}
        ref = by[arms[0]]
        L += ['', f'layout {lay}',
              f"{'arm':8s} {'4tr+exit':>8s} {'4tr<=180':>8s} {'timeout':>7s} {'stall runs':>10s} {'stalls':>6s} {'longest':>8s} "
              f"{'routed':>6s} {'own':>4s} {'struck':>6s} {'oob':>4s} {'median':>7s}  p(stall-free) p(contact-free)"]
        for n, rs in by.items():
            stall_free = [not r['stalls'] for r in rs]
            clean = [r['routed_contact_steps'] == 0 and r['contact_steps'] == 0 and r['struck_steps'] == 0 for r in rs]
            ps = '-' if n == arms[0] else '%.3f (%d/%d)   %.3f (%d/%d)' % (
                *sign_p(stall_free, [not r['stalls'] for r in ref]),
                *sign_p(clean, [r['routed_contact_steps'] == 0 and r['contact_steps'] == 0 and r['struck_steps'] == 0 for r in ref]))
            L.append(f"{n:8s} {sum(r['exited'] and r['trades'] == 4 for r in rs):>5d}/{len(rs):<2d} "
                     f"{sum(r['fourth_beep'] is not None and r['fourth_beep'] <= HEAT_S for r in rs):>8d} "
                     f"{sum(not r['exited'] for r in rs):>7d} {sum(bool(r['stalls']) for r in rs):>10d} "
                     f"{sum(len(r['stalls']) for r in rs):>6d} {max(r['longest_stall'] for r in rs):>8.1f} "
                     f"{sum(r['routed_contact_steps'] > 0 for r in rs):>6d} {sum(r['contact_steps'] > 0 for r in rs):>4d} "
                     f"{sum(r['struck_steps'] > 0 for r in rs):>6d} {sum(bool(r.get('out_of_bounds')) for r in rs):>4d} "
                     f"{statistics.median(r['time_s'] for r in rs):>7.1f}  {ps}")
        for n, rs in by.items():
            for r in rs:
                if r['stalls'] or not r['exited']:
                    L.append(f"  {n} s{r['seed']}: {r['result']} t={r['time_s']} trades={r['trades']} stalls={r['stalls']}")
    txt = '\n'.join(L) + '\n'
    (HERE / f'summary{a.tag}.txt').write_text(txt)
    print(txt)
