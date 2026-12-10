"""Event 4 block-layout risk sweep (trader2d realcar mode `fri` = the Friday stack: safety on + creep 0.10, blocked_for,
turn guard 0.2, PERCEPTION_WAIT 6 s): what if the Trader is not told the blocks, or is told the wrong layout?

Arms (same seeds 0-39, paired against a):
  a    blocks = proposal, Trader told the proposal           (baseline, the Friday card with "proposal")
  b    blocks = proposal, Trader BLIND (tell_trader_blocks False)   (the card with "none", blocks as announced)
  c_in2   blocks = proposal@in2 (every block 2 m nearer the centre), Trader told the proposal   (wrong layout, "proposal")
  c_rot45 blocks = proposal@rot45 (blocks on the diagonals), Trader told the proposal           (wrong layout, "proposal")
  d_in2 / d_rot45  the same wrong physical layouts, Trader BLIND (the card with "none")

    python run_arms.py --workers 4 [--traffic both] [--seeds 40]      -> results_<traffic>.json + summary.txt
"""
import argparse
import json
import math
import multiprocessing as mp
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'simulation' / 'trader2d'))
import realcar  # noqa: E402

ARMS = {'a': ('proposal', None, False), 'b': ('proposal', None, True),
        'c_in2': ('proposal@in2', 'proposal', False), 'c_rot45': ('proposal@rot45', 'proposal', False),
        'd_in2': ('proposal@in2', None, True), 'd_rot45': ('proposal@rot45', None, True)}
KEEP = ('seed', 'result', 'exited', 'time_s', 'trades', 'invalid_beeps', 'contact_steps', 'routed_contact_steps', 'contacts',
        'restarts', 'passed', 'clean', 'longest_stall', 'stopped_s', 'blocked_reorders', 'reorders', 'min_block_gap_m',
        'struck_steps', 'max_pose_err_m')


def job(a):
    arm, seed, traffic = a
    blocks, told, blind = ARMS[arm]
    r = realcar.run_one((seed, 'fri', blocks, traffic, told, blind))
    out = {k: r.get(k) for k in KEEP}
    out.update(arm=arm, traffic=traffic)
    return out


def mcnemar_p(a, b):
    """Exact two-sided sign-test p on paired booleans (a, b per seed)."""
    only_a = sum(x and not y for x, y in zip(a, b))
    only_b = sum(y and not x for x, y in zip(a, b))
    n = only_a + only_b
    if n == 0:
        return 1.0, only_a, only_b
    k = min(only_a, only_b)
    p = min(1.0, 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n)
    return p, only_a, only_b


def wilson(k, n, z=1.96):
    p = k / n
    d = 1 + z * z / n
    c = p + z * z / (2 * n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return 100 * (c - h) / d, 100 * (c + h) / d


def stuck(r):   # a stall > 15 s outside WAIT_POST (the designed 25 s occupied-post wait)
    ls = r.get('longest_stall')
    return bool(ls) and ls[1] > 15. and ls[2] != 'WAIT_POST'


def summarise(rows, arms, traffic):
    by = {arm: sorted((r for r in rows if r['arm'] == arm), key=lambda r: r['seed']) for arm in arms}
    lines = [f"traffic {'on' if traffic else 'off'}  (mode fri, seeds {by['a'][0]['seed']}-{by['a'][-1]['seed']}, n={len(by['a'])})",
             f"{'arm':8s} {'passed':>8s} {'4 trades+exit':>14s} {'timeouts':>9s} {'own contact':>12s} {'routed':>7s} {'stuck>15s':>10s} "
             f"{'restarts':>9s} {'median s':>9s}   p vs a (4+exit / passed)"]
    for arm in arms:
        rs = by[arm]
        n = len(rs)
        full = [bool(r['exited'] and r['trades'] == 4) for r in rs]
        ref = [bool(r['exited'] and r['trades'] == 4) for r in by['a']]
        ok = [bool(r['passed']) for r in rs]
        ref_ok = [bool(r['passed']) for r in by['a']]
        timeouts = sum(not r['exited'] for r in rs)
        p1 = mcnemar_p(full, ref)
        p2 = mcnemar_p(ok, ref_ok)
        lo, hi = wilson(sum(full), n)
        lines.append(f"{arm:8s} {sum(ok):>5d}/{n:<2d} {sum(full):>8d}/{n:<2d}   {timeouts:>9d} {sum(r['contact_steps'] > 0 for r in rs):>12d} "
                     f"{sum(r['routed_contact_steps'] > 0 for r in rs):>7d} {sum(stuck(r) for r in rs):>10d} "
                     f"{sum(r['restarts'] for r in rs):>9d} {sorted(r['time_s'] for r in rs)[n // 2]:>9.0f}   "
                     f"{p1[0]:.3f} (a-only {p1[1]}, arm-only {p1[2]}) / {p2[0]:.3f}   4+exit 95% [{lo:.0f}, {hi:.0f}]")
        bad = [r['seed'] for r, f in zip(rs, full) if not f]
        if bad and arm != 'a':
            lines.append(f"           lost 4 trades+exit, seeds {bad}: " + '; '.join(
                f"s{r['seed']} {(r['result'] or '')[:40]}" for r in rs if r['seed'] in bad[:6]))
    return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seeds', type=int, default=40)
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--traffic', choices=('on', 'off', 'both'), default='both')
    ap.add_argument('--arms', default=','.join(ARMS))
    a = ap.parse_args()
    arms = a.arms.split(',')
    out = []
    for traffic in ((True, False) if a.traffic == 'both' else (a.traffic == 'on',)):
        jobs = [(arm, s, traffic) for arm in arms for s in range(a.seeds)]
        with mp.Pool(a.workers) as pool:
            rows = pool.map(job, jobs, chunksize=1)
        tag = 'traffic_on' if traffic else 'traffic_off'
        (HERE / f'results_{tag}.json').write_text(json.dumps(rows, default=list))
        out += summarise(rows, arms, traffic) + ['']
        (HERE / 'summary.txt').write_text('\n'.join(out))
        print('\n'.join(out), flush=True)


if __name__ == '__main__':
    main()
