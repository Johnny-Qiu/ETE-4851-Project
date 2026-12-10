"""Paired bench of the sampled-arc passing planner (robot_navigation/pass_planner.py, default off) on trader2d realcar
`fri` with traffic. Arms: off (fri), all (opp+crab+front), opp, front, crab (crab only, for reference).
    python bench.py --workers 4 --seeds 0-39,100-139
"""
import argparse, collections, json, math, multiprocessing as mp, sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'simulation' / 'trader2d'))
import realcar  # noqa: E402

ARMS = {'off': 'fri', 'all': 'fri_pass_all', 'opp': 'fri_pass_opp', 'front': 'fri_pass_front', 'fixed': 'fri_pass_fixed', 'wc': 'fri', 'wc_all': 'fri_pass_all', 'drift': 'fri_pass_all_drift',
        'v5': 'fri_pass_v5', 'v5d': 'fri_pass_v5_drift', 'v5dn': 'fri_pass_v5_drift_nohold'}   # v5: crab-only, strict trigger, base_node crab_hold; run with BENCH_WC=1   # wc*: TRADER_WAIT_CLEAR=3.0 (33df44a, the likely Friday default)
KEEP = ('seed', 'result', 'exited', 'time_s', 'trades', 'passed', 'contact_steps', 'routed_contact_steps', 'struck_steps',
        'contacts', 'restarts', 'passing_steps', 'pass_modes', 'crab_s', 'longest_stall', 'min_other_gap_m')


def job(a):
    arm, seed = a
    import os
    if arm.startswith('wc') or os.environ.get('BENCH_WC'):
        os.environ['TRADER_WAIT_CLEAR'] = '3.0'
    r = realcar.run_one((seed, ARMS[arm], 'proposal', True))
    os.environ.pop('TRADER_WAIT_CLEAR', None)
    out = {k: r.get(k) for k in KEEP}
    out['arm'] = arm
    return out


def sign_p(a, b):
    x = sum(p and not q for p, q in zip(a, b)); y = sum(q and not p for p, q in zip(a, b)); n = x + y
    return (1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, i) for i in range(min(x, y) + 1)) / 2 ** n)), x, y


def summarise(rows, arms):
    by = {a: sorted((r for r in rows if r['arm'] == a), key=lambda r: r['seed']) for a in arms}
    L = [f"n={len(by['off'])} seeds, traffic on, mode fri",
         f"{'arm':6s} {'4tr+exit':>9s} {'timeout':>8s} {'routed':>7s} {'own':>4s} {'struck':>7s} {'median s':>9s} {'mean s':>7s} {'pass-steps':>10s}  p vs off (routed-free / 4tr+exit / time<off)"]
    for a in arms:
        rs = by[a]; n = len(rs)
        full = [bool(r['exited'] and r['trades'] == 4) for r in rs]
        clean = [r['routed_contact_steps'] == 0 and r['contact_steps'] == 0 for r in rs]
        off_full = [bool(r['exited'] and r['trades'] == 4) for r in by['off']]
        off_clean = [r['routed_contact_steps'] == 0 and r['contact_steps'] == 0 for r in by['off']]
        faster = [p['time_s'] > q['time_s'] + 1 for p, q in zip(by['off'], rs)]
        slower = [q['time_s'] > p['time_s'] + 1 for p, q in zip(by['off'], rs)]
        pc, pf, pt = sign_p(clean, off_clean), sign_p(full, off_full), sign_p(faster, slower)
        ts = sorted(r['time_s'] for r in rs)
        L.append(f"{a:6s} {sum(full):>6d}/{n:<2d} {sum(not r['exited'] for r in rs):>8d} {sum(r['routed_contact_steps'] > 0 for r in rs):>7d} "
                 f"{sum(r['contact_steps'] > 0 for r in rs):>4d} {sum(r['struck_steps'] > 0 for r in rs):>7d} {ts[n // 2]:>9.0f} {sum(ts) / n:>7.1f} "
                 f"{sum(r['passing_steps'] or 0 for r in rs):>10d}  {pc[0]:.3f} ({pc[1]}/{pc[2]}) / {pf[0]:.3f} ({pf[1]}/{pf[2]}) / {pt[0]:.3f} ({pt[1]}/{pt[2]})")
        lost = [r['seed'] for r, f, g in zip(rs, full, off_full) if g and not f]
        if lost and a != 'off':
            L.append(f"        lost vs off (4 trades+exit): seeds {lost}")
    return L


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
    ap.add_argument('--arms', default=','.join(ARMS))
    ap.add_argument('--tag', default='')
    a = ap.parse_args()
    arms = a.arms.split(',')
    jobs = [(arm, s) for s in parse(a.seeds) for arm in arms]
    with mp.Pool(a.workers) as pool:
        rows = pool.map(job, jobs, chunksize=1)
    (HERE / f'results{a.tag}.json').write_text(json.dumps(rows, default=list))
    gain = set(json.loads((HERE.parents[2] / 'simulation/trader2d/seed_lists/goto_struck_fri_2026-12-09.json').read_text())
               ['classes']['3_crossing_or_head_on']['seeds'])   # functional-hollerith 08e8828: head-on passes 0.23-0.28 m off centre
    txt = ''
    for name, keep in (('ALL', lambda r: True), ('GAIN SET (head-on GO_TO_POST contact seeds)', lambda r: r['seed'] in gain),
                       ('DO-NO-HARM SET (the rest)', lambda r: r['seed'] not in gain)):
        sub = [r for r in rows if keep(r)]
        if sub:
            txt += '=== ' + name + ' (n=%d)' % len({r['seed'] for r in sub}) + chr(10) + chr(10).join(summarise(sub, arms)) + chr(10) * 2
    (HERE / f'summary{a.tag}.txt').write_text(txt)
    print(txt)
