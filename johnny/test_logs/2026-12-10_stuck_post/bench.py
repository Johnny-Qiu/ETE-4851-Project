"""Robot stuck in a post all heat (TASKS row, Johnny 04:40). trader2d realcar `fri` + crab dodge v5 (fri_pass_v5) +
TRADER_WAIT_CLEAR=3.0. One rival parked docked in post P for the whole heat (the pose trader_traffic's dumb traders dock
at), plus 1 moving rival (trader_traffic's 'counter': our order reversed, meets us head-on). Seeds 0-9 x each of the
4 posts. Expected (trader.py, SHARED_NOTES 04:45 item 5): wait OCCUPIED_WAIT_S 25 s -> REORDER -> when P is the last
post, drive in to <= 0.35 m of the robot, beep 0.5 s (ATTEMPTED / blocked_attempt_not_trade), exit. 3 trades.
Arms: base (today), close (TRADER_BLOCKED_CLOSE=0.1: creep to the 0.35 m gate / reflex stop, beep, leave as after a
trade; only at the last post), early (the same + close-early: a robot still for STUCK_S when the wait ends is attempted
right then, at any post). 'close' = early with trader.STUCK_S = inf. HEAT_S = the Event 4 heat (3:00).
Run it from a tree whose trader.py has blocked_close (else 'close' = 'base').
    python bench.py --workers 2 --seeds 0-9 [--arms base,close] [--mode fri_pass_v5] [--tag _x]
"""
import argparse, collections, json, math, multiprocessing as mp, os, statistics, sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'simulation' / 'trader2d'))
sys.path.insert(0, str(ROOT / 'simulation' / 'coppeliasim' / 'runtime'))
import realcar  # noqa: E402
from trader2d import POSTS, TraderConfig  # noqa: E402
from trader_traffic import SIZE  # noqa: E402
from robot_navigation.event_common import corners, exterior_gap  # noqa: E402

BY_ID = {p['id']: p for p in POSTS}
ARMS = {'base': None, 'close': '0.1', 'early': '0.1'}
HEAT_S = 180.


def parked(pid, until=1e4):
    p = BY_ID[pid]
    nx, ny = p['outward']
    ox, oy = p['opening']
    x, y, yaw = ox - nx * .01, oy - ny * .01, p['staging'][2]     # trader_traffic.dumb_trader's docked pose
    return dict(id='parked', keyframes=[[0., x, y, yaw], [until, x, y, yaw]], speed_mps=0., order=[pid], direction=1, **SIZE)


def job(a):
    seed, pid, mode, arm = a
    os.environ['TRADER_WAIT_CLEAR'] = '3.0'
    os.environ.pop('TRADER_BLOCKED_CLOSE', None)
    if ARMS[arm]:
        os.environ['TRADER_BLOCKED_CLOSE'] = ARMS[arm]
    from robot_navigation import trader
    if hasattr(trader, 'STUCK_S'):
        trader.STUCK_S = math.inf if arm == 'close' else 20.
    cfg = TraderConfig(seed=seed, blocks='proposal', traffic=True)
    run = realcar.RealCarRun(cfg, realcar.MODES[mode])
    pk = parked(pid)
    run.traders = [pk] + [t for t in run.traders if t['id'] == 'counter']
    box = corners(tuple(pk['keyframes'][0][1:]), pk['length_m'], pk['width_m'])
    seen = dict(beep_gap=None, blocked_at_beep=None, back_s=0.)
    tick = run.core.tick

    def spy(o):
        d = tick(o)
        if d.state == 'ATTEMPTED' and seen['beep_gap'] is None:
            seen['beep_gap'] = round(exterior_gap(run.car.footprint(), box), 3)   # true footprint vs the parked robot
            seen['blocked_at_beep'] = round(o.blocked_for, 2)
        if d.result == 'blocked attempt: backing out':
            seen['back_s'] = round(seen['back_s'] + run.cfg.dt, 2)
        return d
    run.core.tick = spy
    s = run.run()
    tr = run.transitions
    att = [t for t, st, _ in tr if st == 'ATTEMPTED']
    events = sorted([t for t, st, _ in tr if st in ('BEEP', 'ATTEMPTED')])   # trade beeps + attempt beeps
    out = {k: s.get(k) for k in ('seed', 'result', 'exited', 'time_s', 'trades', 'order', 'contact_steps', 'routed_contact_steps',
                                 'struck_steps', 'contacts', 'restarts', 'passing_steps', 'pass_modes', 'crab_s', 'longest_stall',
                                 'min_other_gap_m', 'invalid_beeps')}
    out.update(seen)
    out.update(post=pid, mode=mode, arm=arm, attempt_s=att[0] if att else None, attempts=len(att),
               reorders=sum(st == 'REORDER' for _, st, _ in tr), fourth_s=events[3] if len(events) >= 4 else None,
               early=getattr(run.core, 'early_attempts', None), first_wait_s=next((t for t, st, _ in tr if st == 'WAIT_POST'), None),
               last_states=[(round(t, 1), st, r) for t, st, r in tr[-12:]])
    return out


def parse(s):
    out = []
    for part in s.split(','):
        lo, _, hi = part.partition('-')
        out += list(range(int(lo), int(hi or lo) + 1))
    return out


def ok(r):
    return r['exited'] and r['trades'] == 3 and r['attempts'] == 1


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--seeds', default='0-9')
    ap.add_argument('--posts', default=','.join(p['id'] for p in POSTS))
    ap.add_argument('--mode', default='fri_pass_v5')
    ap.add_argument('--arms', default='base,close')
    ap.add_argument('--tag', default='')
    a = ap.parse_args()
    arms, posts = a.arms.split(','), a.posts.split(',')
    jobs = [(s, p, a.mode, arm) for arm in arms for p in posts for s in parse(a.seeds)]
    with mp.Pool(a.workers) as pool:
        rows = pool.map(job, jobs, chunksize=1)
    (HERE / f'results{a.tag}.json').write_text(json.dumps(rows, default=list, indent=1))
    L = [f'mode {a.mode}, TRADER_WAIT_CLEAR=3.0, parked robot in post P all heat + moving counter, seeds {a.seeds}',
         f"{'arm':6s} {'post':7s} {'n':>3s} {'3tr+att+exit':>12s} {'attempt':>8s} {'beep s med (min-max)':>21s} "
         f"{'exit s med (max)':>17s} {'4 beeps<=180':>12s} {'exit<=180':>9s} {'timeout':>8s} {'own':>4s} {'routed':>7s} {'struck':>7s} "
         f"{'beep gap m med (max)':>21s}  trades"]
    for arm in arms:
        for p in posts + ['ALL']:
            rs = [r for r in rows if r['arm'] == arm and p in (r['post'], 'ALL')]
            n = len(rs)
            at = sorted(r['attempt_s'] for r in rs if r['attempt_s'] is not None)
            ex = sorted(r['time_s'] for r in rs if r['exited'])
            gp = sorted(r['beep_gap'] for r in rs if r['beep_gap'] is not None)
            L.append(f"{arm:6s} {p:7s} {n:>3d} {sum(map(ok, rs)):>9d}/{n:<2d} {len(at):>5d}/{n:<2d} "
                     f"{(f'{statistics.median(at):.0f} ({at[0]:.0f}-{at[-1]:.0f})' if at else '-'):>21s} "
                     f"{(f'{statistics.median(ex):.0f} ({ex[-1]:.0f})' if ex else '-'):>17s} "
                     f"{sum(r['fourth_s'] is not None and r['fourth_s'] <= HEAT_S for r in rs):>9d}/{n:<2d} "
                     f"{sum(r['exited'] and r['time_s'] <= HEAT_S for r in rs):>6d}/{n:<2d} {sum(not r['exited'] for r in rs):>8d} "
                     f"{sum(r['contact_steps'] > 0 for r in rs):>4d} {sum(r['routed_contact_steps'] > 0 for r in rs):>7d} "
                     f"{sum(r['struck_steps'] > 0 for r in rs):>7d} {(f'{statistics.median(gp):.2f} ({gp[-1]:.2f})' if gp else '-'):>21s}  "
                     f"{dict(sorted(collections.Counter(r['trades'] for r in rs).items()))}")
    L.append('')
    for r in rows:
        if not ok(r) or r['contact_steps'] or r['routed_contact_steps']:
            L.append(f"! {r['arm']} {r['post']} seed {r['seed']}: {r['result']} t={r['time_s']} trades={r['trades']} "
                     f"attempts={r['attempts']} beep_gap={r['beep_gap']} reorders={r['reorders']} contacts={r['contacts']} "
                     f"stall={r['longest_stall']} last={r['last_states'][-5:]}")
    txt = '\n'.join(L) + '\n'
    (HERE / f'summary{a.tag}.txt').write_text(txt)
    print(txt)
