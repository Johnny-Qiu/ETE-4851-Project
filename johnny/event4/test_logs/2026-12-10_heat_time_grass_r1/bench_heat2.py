"""Predictive-beep bench: Friday line (fri + TRADER_MIN_REQUEST 0.30) vs predictive_beep_s; true back-wall gap at each
beep start and the closest gap during the beep (the stop after it). usage: bench_beep.py <modes> <traffic 0|1> <out.json>"""
import json, sys, math, collections, multiprocessing as mp
from pathlib import Path
from dataclasses import replace
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / 'simulation' / 'trader2d'))
import realcar, trader2d  # noqa: E402
F = replace(realcar.MODES["fri"], min_speed=.15, trader={**realcar.MODES["fri"].trader, "wait_clear_m": 3.})   # arm 1: grass floor 0.21 everywhere (~0.15 m/s, J35) + wait_clear 3.0
realcar.MODES['h1_fri15'] = F
realcar.MODES["h2_move216"] = replace(F, min_speed_move=.216)
realcar.MODES["h3_move30"] = replace(F, min_speed_move=.30)
realcar.MODES["h4_req25"] = replace(F, trader={**F.trader, "slow_move_mps": .25})
for _v in ():
    realcar.MODES[f'fri15_slow{_v}'] = replace(F, trader={**F.trader, 'slow_move_mps': _v / 100})
POSTS = {p['id']: p for p in trader2d.POSTS}
NOSE = trader2d.SIZE[0] / 2
REC = []
DOCKS = []
SLOW = [math.inf]       # closest gap to another robot while we move slowly (<= 0.31 m/s) outside DOCK / BEEP
from robot_navigation.event_common import corners, exterior_gap  # noqa: E402

def gap(pose, post):
    x, y, yaw = pose
    nx, ny = post['outward']; ox, oy = post['opening']
    bx, by = ox - nx * post['pocket_depth_m'], oy - ny * post['pocket_depth_m']
    facing = -(math.cos(yaw) * nx + math.sin(yaw) * ny)
    return ((x - bx) * nx + (y - by) * ny) / max(facing, 1e-3) - NOSE

_orig = trader2d.TraderRun.step
def step(self):
    before = getattr(self.core, 'state', None)
    r = _orig(self)
    st = getattr(self.core, 'state', None)
    pid = self.core.order[0] if getattr(self.core, 'order', None) else None
    if st == 'BEEP' and before != 'BEEP' and pid:
        REC.append(dict(post=pid, t=round(self.t, 2), start=gap(self.car.pose, POSTS[pid]), v=round(self.car.v, 3), min=None))
    if self.others and 0 < abs(self.car.v) <= .31 and st not in ('DOCK', 'BEEP'):
        me = corners(self.car.pose, trader2d.SIZE[0], trader2d.SIZE[1])
        SLOW[0] = min(SLOW[0], min(exterior_gap(me, corners(o[:3], o[3], o[4])) for o in self.others))
    if st == 'DOCK' and before != 'DOCK' and pid:
        p = POSTS[pid]; nx, ny = p['outward']; sx, sy, syaw = p['staging']; x, y, yaw = self.car.pose
        DOCKS.append(dict(post=pid, lateral=round(-(x - sx) * ny + (y - sy) * nx, 3), along=round((x - sx) * nx + (y - sy) * ny, 3),
                          yaw=round(math.remainder(yaw - syaw, 2 * math.pi), 3)))
    if REC and st == 'BEEP' and REC[-1]['post'] == pid:
        g = gap(self.car.pose, POSTS[pid])
        REC[-1]['min'] = g if REC[-1]['min'] is None else min(REC[-1]['min'], g)
    return r
trader2d.TraderRun.step = step

def one(args):
    seed, mode, traffic = args
    REC.clear(); SLOW[0] = math.inf; DOCKS.clear()
    s = realcar.run_one((seed, mode, 'proposal', traffic))
    dock_contacts = sum(1 for k, (t, st, *_) in (s.get('contacts') or {}).items() if str(st).startswith(('DOCK', 'BEEP')))
    return dict(seed=seed, mode=mode, result=s['result'], trades=s['trades'], passed=s['passed'], time_s=s['time_s'],
                contact_steps=s['contact_steps'], dock_contacts=dock_contacts, invalid_beeps=len(s.get('invalid_beeps') or []), traffic=traffic, restarts=s.get('restarts'), dock_starts=list(DOCKS),
                slow_min_gap=None if SLOW[0] == math.inf else round(SLOW[0], 3), struck_steps=s.get('struck_steps'),
                beeps=[dict(b, start=round(b['start'], 4), min=round(b['min'], 4)) for b in REC])

if __name__ == '__main__':
    modes, out = sys.argv[1].split(','), sys.argv[3]
    traffic_seeds = list(range(0, 40)) + list(range(100, 140))
    jobs = [(s, m, True) for m in modes for s in traffic_seeds] + [(s, m, False) for m in modes for s in range(200, 240)]
    rows = []
    with mp.Pool(4) as p, Path(out + 'l').open('w') as f:
        for r in p.imap_unordered(one, jobs, chunksize=1):
            rows.append(r); f.write(json.dumps(r) + chr(10)); f.flush()
    Path(out).write_text(json.dumps(rows, indent=1))
    for m in modes:
        rs = [r for r in rows if r['mode'] == m]
        b = sorted(x['min'] for r in rs for x in r['beeps'])
        print(m, 'trades', sum(r['trades'] for r in rs), 'passed', sum(r['passed'] for r in rs), 'docks', len(b),
              'stop gap median', b[len(b) // 2] if b else None, '<0.035', sum(x < .035 for x in b), '<0.03', sum(x < .03 for x in b),
              '>0.07', sum(x > .07 for x in b), 'dock contacts runs', sum(r['dock_contacts'] > 0 for r in rs), 'invalid beeps', sum(r['invalid_beeps'] for r in rs))
