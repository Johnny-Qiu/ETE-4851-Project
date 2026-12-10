"""Occupied wait vs Trader speed (TASKS row, Johnny 05:30: "at 1.5 m/s can't we do the next post and come back inside
25 s?"). trader2d realcar `fri_pass_v5` (Friday stack + crab dodge v5) + TRADER_WAIT_CLEAR=3.0 + traffic (rival +
counter), proposal blocks. Arms: Trader speed 1.0 / 1.5 m/s (TradingPost speed AND the follower's max_speed) x
OCCUPIED_WAIT_S 8 / 15 / 25. Paired seeds 0-39 + 100-139.
'Meets again' = after a REORDER, the next post we go to is busy too (a WAIT_POST before the next trade beep).
    python bench.py --workers 3 --seeds 0-39,100-139 [--tag _x]
"""
import argparse, collections, json, math, multiprocessing as mp, os, statistics, sys
from dataclasses import replace
from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'simulation' / 'trader2d'))
import realcar  # noqa: E402
from trader2d import TraderConfig  # noqa: E402

SPEEDS = (1.0, 1.5)
WAITS = (8., 15., 25.)
ARMS = {f'v{s:g}_w{w:g}': (s, w) for s in SPEEDS for w in WAITS}


def mode(speed, wait):
    base = realcar.MODES['fri_pass_v5']
    return replace(base, trader={**base.trader, 'speed': speed, 'occupied_wait_s': wait},
                   follower={**base.follower, 'max_speed': speed})


def job(a):
    arm, seed = a
    os.environ['TRADER_WAIT_CLEAR'] = '3.0'
    os.environ.pop('TRADER_BLOCKED_CLOSE', None)
    run = realcar.RealCarRun(TraderConfig(seed=seed, blocks='proposal', traffic=True), mode(*ARMS[arm]))
    peak = [0.]
    step = run.step

    def spy():
        more = step()
        peak[0] = max(peak[0], run.car.v)
        return more
    run.step = spy
    s = run.run()
    tr = run.transitions
    reorders = meets = 0
    for i, (t, st, _) in enumerate(tr):
        if st == 'REORDER':
            reorders += 1
            for _, st2, _ in tr[i + 1:]:
                if st2 in ('BEEP', 'REORDER', 'ATTEMPTED'):
                    break
                if st2 == 'WAIT_POST':
                    meets += 1
                    break
    beeps = [t for t, st, _ in tr if st == 'BEEP']
    out = {k: s.get(k) for k in ('seed', 'result', 'exited', 'time_s', 'trades', 'contact_steps', 'routed_contact_steps',
                                 'struck_steps', 'contacts', 'restarts', 'passing_steps', 'crab_s', 'longest_stall', 'min_other_gap_m')}
    out.update(arm=arm, reorders=reorders, meets_again=meets, attempts=sum(st == 'ATTEMPTED' for _, st, _ in tr),
               waits=sum(st == 'WAIT_POST' for _, st, _ in tr), fourth_beep_s=beeps[3] if len(beeps) >= 4 else None,
               peak_v=round(peak[0], 2))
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
    ap.add_argument('--arms', default=','.join(ARMS))
    ap.add_argument('--tag', default='')
    a = ap.parse_args()
    arms = a.arms.split(',')
    jobs = [(arm, s) for s in parse(a.seeds) for arm in arms]
    with mp.Pool(a.workers) as pool:
        rows = pool.map(job, jobs, chunksize=1)
    (HERE / f'results{a.tag}.json').write_text(json.dumps(rows, default=list, indent=1))
    by = {arm: sorted((r for r in rows if r['arm'] == arm), key=lambda r: r['seed']) for arm in arms}
    ref = by.get('v1_w25')
    L = [f'fri_pass_v5 + TRADER_WAIT_CLEAR=3.0 + traffic, proposal blocks, seeds {a.seeds}; p = sign test vs v1_w25 (today)',
         f"{'arm':8s} {'4tr<=180s':>9s} {'4tr+exit':>9s} {'timeout':>8s} {'routed':>7s} {'own':>4s} {'struck':>7s} {'median s':>9s} "
         f"{'4th beep med':>13s} {'reorders':>9s} {'meets again':>12s}  p(4tr+exit) p(contact-free) p(faster)"]
    for arm in arms:
        rs = by[arm]; n = len(rs)
        full = [bool(r['exited'] and r['trades'] == 4) for r in rs]
        f180 = sum(r['fourth_beep_s'] is not None and r['fourth_beep_s'] <= 180 for r in rs)
        clean = [r['routed_contact_steps'] == 0 and r['contact_steps'] == 0 and r['struck_steps'] == 0 for r in rs]
        b4 = sorted(r['fourth_beep_s'] for r in rs if r['fourth_beep_s'] is not None)
        if ref and arm != 'v1_w25':
            rf = [bool(r['exited'] and r['trades'] == 4) for r in ref]
            rc = [r['routed_contact_steps'] == 0 and r['contact_steps'] == 0 and r['struck_steps'] == 0 for r in ref]
            fast = [q['time_s'] + 1 < p['time_s'] for p, q in zip(ref, rs)]
            slow = [q['time_s'] > p['time_s'] + 1 for p, q in zip(ref, rs)]
            ps = '%.3f (%d/%d)  %.3f (%d/%d)  %.3f (%d/%d)' % (*sign_p(full, rf), *sign_p(clean, rc), *sign_p(fast, slow))
        else:
            ps = '-'
        L.append(f"{arm:8s} {f180:>6d}/{n:<2d} {sum(full):>6d}/{n:<2d} {sum(not r['exited'] for r in rs):>8d} "
                 f"{sum(r['routed_contact_steps'] > 0 for r in rs):>7d} {sum(r['contact_steps'] > 0 for r in rs):>4d} "
                 f"{sum(r['struck_steps'] > 0 for r in rs):>7d} {statistics.median(r['time_s'] for r in rs):>9.0f} "
                 f"{(f'{statistics.median(b4):.0f}' if b4 else '-'):>13s} {sum(r['reorders'] for r in rs):>9d} "
                 f"{sum(r['meets_again'] for r in rs):>12d}  {ps}")
    txt = '\n'.join(L) + '\n'
    (HERE / f'summary{a.tag}.txt').write_text(txt)
    print(txt)
