"""Event 4 vs the 3:00 heat (planner 09:00). trader2d realcar Friday line: fri_pass_v5 + TRADER_WAIT_CLEAR=3.0 +
TRADER_BLOCKED_CLOSE=0.1 (close-early) + traffic (rival + counter), proposal blocks, seeds 0-39 + 100-139.
Arms: line (today's Friday line), exit180 (+ TRADER_EXIT_BY=180: skip the rest and exit when one more trade would end
after the heat), plus any extra arm given as name=ENV=value[;ENV=value].
Per heat: exit time, trades, contacts, and the time spent in each Trader state (from run.transitions) for the budget.
Finish = exit by HEAT_S (180); game_go --max-s 190 stops the car at 190 s.
    python bench.py --workers 3 [--seeds 0-39,100-139] [--arms line,exit180] [--tag _x]
"""
import argparse, collections, json, math, multiprocessing as mp, os, statistics, sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'simulation' / 'trader2d'))
import realcar  # noqa: E402
from trader2d import TraderConfig  # noqa: E402

HEAT_S = 180.
BASE_ENV = {'TRADER_WAIT_CLEAR': '3.0', 'TRADER_BLOCKED_CLOSE': '0.1'}
ARMS = {'line': {}, 'exit180': {'TRADER_EXIT_BY': '180'}}
KNOWN = ('TRADER_WAIT_CLEAR', 'TRADER_BLOCKED_CLOSE', 'TRADER_EXIT_BY')


def bucket(state, result):
    if state == 'GO_TO_POST':
        if result == 'prestage':
            return 'drive (to prestage)'
        if result and 'closing to the robot' in result:
            return 'stuck-post creep'
        return 'drive (prestage -> staging)'
    if state == 'WAIT_POST':
        return 'wait_post'
    if state in ('STAGE_STOP', 'DOCK', 'DOCK_WAIT_PERCEPTION', 'TRADE_INVALID'):
        return 'stage stop + dock creep'
    if state == 'BEEP':
        return 'beep'
    if state in ('UNDOCK', 'UNDOCK_STOP', 'UNDOCK_COMPLETE'):
        return 'undock'
    if state.startswith('DEPART'):
        return 'depart (turn / pull / align)'
    if state == 'YIELD':
        return 'yield'
    if state == 'EXIT':
        return 'exit drive'
    return 'other (' + state + ')'


def job(a):
    arm, seed, env, mode = a
    for k in [k for k in os.environ if k.startswith('TRADER_')]:
        os.environ.pop(k)
    os.environ.update(BASE_ENV)
    os.environ.update(env)
    run = realcar.RealCarRun(TraderConfig(seed=seed, blocks='proposal', traffic=True), realcar.MODES[mode])
    s = run.run()
    tr = run.transitions + [(s['time_s'], 'END', None)]
    budget = collections.Counter()
    for (t0, st, res), (t1, _, _) in zip(tr, tr[1:]):
        budget[bucket(st, res)] += t1 - t0
    if tr and tr[0][0] > 0:
        budget['start (before first decision)'] += tr[0][0]
    out = {k: s.get(k) for k in ('seed', 'result', 'exited', 'time_s', 'trades', 'contact_steps', 'routed_contact_steps',
                                 'struck_steps', 'contacts', 'restarts', 'passing_steps', 'crab_s')}
    out.update(arm=arm, mode=mode, early_exits=getattr(run.core, 'early_exits', None), budget={k: round(v, 2) for k, v in budget.items()}, late_skips=getattr(run.core, 'late_skips', None),
               attempts=sum(st == 'ATTEMPTED' for _, st, _ in run.transitions),
               beeps=[round(t, 1) for t, st, _ in run.transitions if st == 'BEEP'])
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
    ap.add_argument('--workers', type=int, default=3)
    ap.add_argument('--seeds', default='0-39,100-139')
    ap.add_argument('--arms', default='line,exit180', help="names from ARMS or name=ENV=value[;ENV=value]")
    ap.add_argument('--tag', default='')
    ap.add_argument('--mode', default='fri_pass_v5', help='realcar mode (fri_real = Friday stack + df6da15 realism)')
    a = ap.parse_args()
    arms = {}
    for spec in a.arms.split(','):
        name, _, rest = spec.partition('=')
        arms[name] = ARMS[name] if not rest else dict(kv.split('=', 1) for kv in rest.split(';'))
    jobs = [(name, s, env, a.mode) for s in parse(a.seeds) for name, env in arms.items()]
    with mp.Pool(a.workers) as pool:
        rows = pool.map(job, jobs, chunksize=1)
    (HERE / f'results{a.tag}.json').write_text(json.dumps(rows, default=list, indent=1))
    by = {n: sorted((r for r in rows if r['arm'] == n), key=lambda r: r['seed']) for n in arms}
    ref = by[next(iter(arms))]
    L = [f"Friday line {BASE_ENV} + {a.mode} + traffic, seeds {a.seeds}; finish = exit by {HEAT_S:.0f} s; p = sign test vs {next(iter(arms))}",
         f"{'arm':10s} {'finish<=180':>11s} {'trades at finish':>17s} {'4tr finish':>10s} {'exit<=190':>9s} {'timeout':>8s} "
         f"{'routed':>7s} {'own':>4s} {'struck':>7s} {'exit med':>9s} {'late skips':>10s}  p(finish) p(contact-free)"]
    for n, rs in by.items():
        k = len(rs)
        fin = [bool(r['exited'] and r['time_s'] <= HEAT_S) for r in rs]
        clean = [r['routed_contact_steps'] == 0 and r['contact_steps'] == 0 for r in rs]
        tf = collections.Counter(r['trades'] for r, f in zip(rs, fin) if f)
        ps = '-' if rs is ref else '%.3f (%d/%d)  %.3f (%d/%d)' % (
            *sign_p(fin, [bool(r['exited'] and r['time_s'] <= HEAT_S) for r in ref]),
            *sign_p(clean, [r['routed_contact_steps'] == 0 and r['contact_steps'] == 0 for r in ref]))
        L.append(f"{n:10s} {sum(fin):>8d}/{k:<2d} {str(dict(sorted(tf.items()))):>17s} {sum(f and r['trades'] == 4 for r, f in zip(rs, fin)):>10d} "
                 f"{sum(r['exited'] and r['time_s'] <= 190 for r in rs):>9d} {sum(not r['exited'] for r in rs):>8d} "
                 f"{sum(r['routed_contact_steps'] > 0 for r in rs):>7d} {sum(r['contact_steps'] > 0 for r in rs):>4d} "
                 f"{sum(r['struck_steps'] > 0 for r in rs):>7d} {statistics.median(r['time_s'] for r in rs):>9.1f} "
                 f"{sum(r['late_skips'] or 0 for r in rs):>10d}  {ps}")
    L.append('')
    for n, rs in by.items():
        keys = sorted({k for r in rs for k in r['budget']})
        tot = sum(sum(r['budget'].values()) for r in rs) / len(rs)
        L.append(f'time budget, arm {n} (mean s per heat; median heat {statistics.median(r["time_s"] for r in rs):.1f} s; mean {tot:.1f} s)')
        for k in sorted(keys, key=lambda k: -sum(r['budget'].get(k, 0) for r in rs)):
            v = [r['budget'].get(k, 0.) for r in rs]
            L.append(f"  {k:32s} mean {sum(v) / len(v):6.1f}  median {statistics.median(v):6.1f}  share {100 * sum(v) / len(v) / tot:5.1f} %")
        L.append('')
    txt = '\n'.join(L) + '\n'
    (HERE / f'summary{a.tag}.txt').write_text(txt)
    print(txt)
