"""Job C (planner 12-11 00:45): pre-staging OFF (bd57a69 default) vs TRADER_PRESTAGE=2.0, paired, on the Job B Friday line.
Event 4 Friday-line regression (planner 2026-12-10 evening): trader2d realcar `fri_real` exactly as FRIDAY_CARD T3:
TRADER_EXIT_BY=180 TRADER_BLOCKED_CLOSE=0.1, wait_clear 3.0 (code default), occupied wait 25 s (code default), crab OFF,
cross_yield OFF, Trader speed limit 1.0 m/s (trader2d default), grass floor 0.216 (realcar GRASS_MIN_MPS).
Arms: two = both scripted rivals (rival + counter), seeds 0-39; one = 'counter' only, seeds 0-19;
parked = a rival parked docked in each post x seeds 0-4 + the moving 'counter'.
Contact classes (C12): struck = a rival drove into us standing still; routed = contact while we drove (at fault);
own = our footprint into a block / post / wall.
    python bench.py --workers 4 [--arms two,one,parked]"""
import argparse, json, multiprocessing as mp, os, statistics, sys
from pathlib import Path
ROOT = Path(os.environ.get('SRC', Path(__file__).resolve().parents[1] / 'src'))
sys.path.insert(0, str(ROOT / 'simulation' / 'trader2d'))
sys.path.insert(0, str(ROOT / 'simulation' / 'coppeliasim' / 'runtime'))
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'robot_navigation'))
import realcar  # noqa: E402
from trader2d import POSTS, TraderConfig  # noqa: E402
from trader_traffic import SIZE  # noqa: E402

ENV = {'TRADER_EXIT_BY': '180', 'TRADER_BLOCKED_CLOSE': '0.1'}
MODE = 'fri_real'
BY_ID = {p['id']: p for p in POSTS}


def parked(pid):
    p = BY_ID[pid]; nx, ny = p['outward']; ox, oy = p['opening']
    x, y, yaw = ox - nx * .01, oy - ny * .01, p['staging'][2]
    return dict(id='parked', keyframes=[[0., x, y, yaw], [1e4, x, y, yaw]], speed_mps=0., order=[pid], direction=1, **SIZE)


def job(a):
    arm, seed, pid, pre = a
    for k in [k for k in os.environ if k.startswith('TRADER_')]:
        os.environ.pop(k)
    os.environ.update(ENV)
    if pre:
        os.environ['TRADER_PRESTAGE'] = pre
    run = realcar.RealCarRun(TraderConfig(seed=seed, blocks='proposal', traffic=True), realcar.MODES[MODE])
    assert not run.real.car_dodge and not os.environ.get('TRADER_CROSS_YIELD')
    if arm == 'one':
        run.traders = [t for t in run.traders if t['id'] == 'counter']
    elif arm == 'parked':
        run.traders = [parked(pid)] + [t for t in run.traders if t['id'] == 'counter']
    rev = dict(episodes=0, s=0., m=0., in_rev=False, by_state={})
    orig = run.step
    APPROACH = ('GO_TO_POST', 'STAGE_STOP', 'DOCK', 'DOCK_WAIT_PERCEPTION', 'WAIT_POST')

    def step():
        ok = orig()
        st = (run.state or '').split('/')[0]
        back = run.car.v < -.03 and st in APPROACH
        if back:
            rev['s'] += run.cfg.dt; rev['m'] += -run.car.v * run.cfg.dt
            if not rev['in_rev']:
                rev['episodes'] += 1; rev['by_state'][st] = rev['by_state'].get(st, 0) + 1
        rev['in_rev'] = back
        return ok
    run.step = step
    s = run.run()
    tr = run.transitions
    beeps = [t for t, st, _ in tr if st == 'BEEP']
    att = [t for t, st, _ in tr if st == 'ATTEMPTED']
    cycles, t0 = [], None
    for t, st, _ in tr:           # trade cycle as James measures it: STAGE_STOP -> DEPART_COMPLETE
        if st == 'STAGE_STOP' and t0 is None:
            t0 = t
        elif st == 'DEPART_COMPLETE' and t0 is not None:
            cycles.append(round(t - t0, 2)); t0 = None
        elif st in ('REORDER', 'WAIT_POST', 'ATTEMPTED'):
            t0 = None
    docks, t0 = [], None
    for t, st, _ in tr:           # dock time: first STAGE_STOP of a visit -> its BEEP
        if st == 'STAGE_STOP' and t0 is None:
            t0 = t
        elif st == 'BEEP' and t0 is not None:
            docks.append(round(t - t0, 2)); t0 = None
        elif st in ('REORDER', 'WAIT_POST', 'ATTEMPTED', 'EXIT'):
            t0 = None
    stage_stops = sum(st == 'STAGE_STOP' for _, st, _ in tr)
    exit_t = s['time_s'] if s.get('exited') else None
    out = {k: s.get(k) for k in ('seed', 'result', 'exited', 'time_s', 'trades', 'contact_steps', 'routed_contact_steps',
                                 'struck_steps', 'contacts', 'longest_stall', 'stopped_s', 'restarts', 'invalid_beeps')}
    out['contacts'] = sorted(f'{k}' for k in (s.get('contacts') or {}))
    out.update(pre=pre or 'off', docks=docks, stage_stops=stage_stops, rev_episodes=rev['episodes'], rev_s=round(rev['s'], 2), rev_m=round(rev['m'], 3), rev_by_state=rev['by_state'], prestage_trans=sum(r == 'prestage' for _, _, r in tr),
               arm=arm, post=pid, exit_s=exit_t, beeps=[round(b, 1) for b in beeps], attempts=[round(x, 1) for x in att],
               beep_gaps=[round(b - a, 1) for a, b in zip(beeps, beeps[1:])], cycles=cycles,
               trades_by_180=sum(b <= 180 for b in beeps), late_skips=getattr(run.core, 'late_skips', None),
               early_exits=getattr(run.core, 'early_exits', None))
    return out


def jobs(arms):
    return [j + (pre,) for pre in (None, '2.0') for j in jobs1(arms)]


def jobs1(arms):
    out = []
    for arm in arms:
        if arm == 'two':
            out += [('two', s, None) for s in range(40)]
        elif arm == 'one':
            out += [('one', s, None) for s in range(20)]
        elif arm == 'parked':
            out += [('parked', s, p['id']) for p in POSTS for s in range(5)]
    return out


def q(xs, f):
    return round(f(xs), 1) if xs else None


def report(rs):
    L = [f'mode {MODE}, env {ENV}, crab off, cross_yield off; HEAD {os.environ.get("HEAD", "?")}']
    for arm in ('two', 'one', 'parked'):
        r = [x for x in rs if x['arm'] == arm]
        if not r:
            continue
        n = len(r); ex = [x['exit_s'] for x in r if x['exit_s'] is not None]
        dist = {k: sum(x['trades'] == k for x in r) for k in range(5)}
        cyc = [c for x in r for c in x['cycles']]; gaps = [g for x in r for g in x['beep_gaps']]
        L += [f'\n== {arm}: {n} heats',
              f'trades mean {statistics.mean(x["trades"] for x in r):.2f}  dist {dist}  trades by 180 s mean {statistics.mean(x["trades_by_180"] for x in r):.2f}',
              f'exit: {len(ex)}/{n} exited  by 180 s {sum(e <= 180 for e in ex)}/{n}  median {q(ex, statistics.median)}  max {q(ex, max)}  > 180: {[(x["seed"], x["post"], x["exit_s"]) for x in r if x["exit_s"] and x["exit_s"] > 180]}',
              f'heat time median {q([x["time_s"] for x in r], statistics.median)}  max {q([x["time_s"] for x in r], max)}',
              f'timeouts (not exited) {[(x["seed"], x["post"], x["result"]) for x in r if not x["exited"]]}',
              f'contacts (C12): struck runs {sum(x["struck_steps"] > 0 for x in r)}  routed (we drove) runs {sum(x["routed_contact_steps"] > 0 for x in r)}  own runs {sum(x["contact_steps"] > 0 for x in r)}',
              f'longest stall max {max((x["longest_stall"][1] or 0) for x in r):.1f} s  stalls > 20 s: {[(x["seed"], x["post"], x["longest_stall"]) for x in r if (x["longest_stall"][1] or 0) > 20]}',
              f'trade cycle (STAGE_STOP->DEPART_COMPLETE) n {len(cyc)} median {q(cyc, statistics.median)} p10 {q(sorted(cyc)[len(cyc)//10:], min)} p90 {q(sorted(cyc)[:max(1, 9*len(cyc)//10)], max)} max {q(cyc, max)}',
              f'beep-to-beep gap median {q(gaps, statistics.median)} min {q(gaps, min)} max {q(gaps, max)}']
        if arm == 'parked':
            L.append(f'attempts {sum(bool(x["attempts"]) for x in r)}/{n}  attempt time median {q([x["attempts"][0] for x in r if x["attempts"]], statistics.median)}  per post: '
                     + ', '.join(f'{p["id"]} {statistics.mean(x["trades"] for x in r if x["post"] == p["id"]):.1f} tr' for p in POSTS))
    return '\n'.join(L)


def sign_p(x, y):
    import math
    n = x + y
    return 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, i) for i in range(min(x, y) + 1)) / 2 ** n)


def report2(rs):
    L = [f'mode {MODE}, env {ENV}, crab off, cross_yield off; HEAD {os.environ.get("HEAD", "?")}; off = no TRADER_PRESTAGE (bd57a69 default), 2.0 = TRADER_PRESTAGE=2.0']
    key = lambda x: (x['arm'], x['seed'], x['post'])
    for arm in ('two', 'one', 'parked'):
        L.append(f'\n==== {arm}')
        for pre in ('off', '2.0'):
            r = [x for x in rs if x['arm'] == arm and x['pre'] == pre]
            if not r:
                continue
            n = len(r); ex = [x['exit_s'] for x in r if x['exit_s'] is not None]
            docks = [d for x in r for d in x['docks']]; nd = max(1, len(docks))
            cyc = [c for x in r for c in x['cycles']]
            L.append(f'[{pre:3s}] n {n} trades {statistics.mean(x["trades"] for x in r):.2f} ({sum(x["trades"] for x in r)}) dist {[sum(x["trades"] == k for x in r) for k in range(5)]} | '
                     f'exit by 180 {sum(e <= 180 for e in ex)}/{n} median {q(ex, statistics.median)} max {q(ex, max)} >180 {[x["seed"] for x in r if x["exit_s"] and x["exit_s"] > 180]} timeouts {sum(not x["exited"] for x in r)} | '
                     f'struck {sum(x["struck_steps"] > 0 for x in r)} routed {sum(x["routed_contact_steps"] > 0 for x in r)} own {sum(x["contact_steps"] > 0 for x in r)} | '
                     f'reverse episodes on approach {sum(x["rev_episodes"] for x in r)} ({sum(x["rev_episodes"] for x in r) / nd:.2f}/dock, {sum(x["rev_episodes"] > 0 for x in r)} heats, {sum(x["rev_m"] for x in r):.2f} m) '
                     f'STAGE_STOP entries/dock {sum(x["stage_stops"] for x in r) / nd:.2f} | dock STAGE_STOP->BEEP n {len(docks)} median {q(docks, statistics.median)} max {q(docks, max)} | cycle median {q(cyc, statistics.median)}')
        a = {key(x): x for x in rs if x['arm'] == arm and x['pre'] == 'off'}; b = {key(x): x for x in rs if x['arm'] == arm and x['pre'] == '2.0'}
        ks = sorted(set(a) & set(b), key=str)
        if ks:
            more = sum(a[k]['trades'] > b[k]['trades'] for k in ks); fewer = sum(a[k]['trades'] < b[k]['trades'] for k in ks)
            sx = sum(bool(a[k]['struck_steps']) and not b[k]['struck_steps'] for k in ks); sy = sum(bool(b[k]['struck_steps']) and not a[k]['struck_steps'] for k in ks)
            rx = sum(bool(a[k]['routed_contact_steps']) and not b[k]['routed_contact_steps'] for k in ks); ry = sum(bool(b[k]['routed_contact_steps']) and not a[k]['routed_contact_steps'] for k in ks)
            fa = sum((a[k]['exit_s'] or 999) < (b[k]['exit_s'] or 999) for k in ks); fb = sum((a[k]['exit_s'] or 999) > (b[k]['exit_s'] or 999) for k in ks)
            L.append(f'paired off vs 2.0: trades more/fewer {more}/{fewer} p {sign_p(more, fewer):.3f}; struck only-off/only-2.0 {sx}/{sy} p {sign_p(sx, sy):.3f}; '
                     f'routed {rx}/{ry} p {sign_p(rx, ry):.3f}; exits earlier/later {fa}/{fb} p {sign_p(fa, fb):.3f}')
    return '\n'.join(L)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--arms', default='two,one,parked')
    ap.add_argument('--out', default=str(Path(__file__).resolve().parent / 'results.json'))
    a = ap.parse_args()
    with mp.Pool(a.workers) as pool:
        rs = pool.map(job, jobs(a.arms.split(',')), chunksize=1)
    Path(a.out).write_text(json.dumps(rs, indent=1))
    txt = report2(rs); print(txt)
    Path(a.out).with_name('summary.txt').write_text(txt + '\n')

