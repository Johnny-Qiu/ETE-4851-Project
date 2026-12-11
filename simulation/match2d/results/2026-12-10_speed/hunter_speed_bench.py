"""Our Hunter at 1.2 vs 1.6 m/s (paired seeds), Friday config as the dashboard sends it: simple controller, 12 m LiDAR,
pinwheel blocks (coin flip per seed), camera gate off, clutter filter off. 2026-12-10, worker 93.

usage: hunter_speed_bench.py <match2d dir> <out.jsonl> <first seed> <n seeds> [processes]
"""
import json, math, multiprocessing as mp, sys, time
from pathlib import Path

M2D = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(M2D))
import match2d                                           # noqa: E402
from match2d import Match, MatchConfig, CarConfig        # noqa: E402
from robot_navigation import hunter as H                 # noqa: E402
from robot_navigation.evader import EVADER_PROFILES      # noqa: E402

import os
LIM = os.environ.get('RANGE_LIM')     # 'hunter' | 'evader': that car's LiDAR sees 5 m dead ahead, 8 m at the sides
FIRST = {}                            # seed -> first time the Hunter's tracker reported the Evader (hunter limit runs)


def limit_m(rel):
    rel = abs(math.degrees(rel))
    return 5. if rel <= 15. else 8. if rel >= 60. else 5. + 3. * (rel - 15.) / 45.


if LIM:
    _scan = match2d.ScanTracker.scan

    def scan(self, pose, objects):
        out = _scan(self, pose, objects)
        mine = self.car is self.cfg.hunter
        if (LIM == 'hunter') != mine:
            return out
        o = self.sensor(pose)
        return [p for p in out if p[3] != 'car' or p[2] <= limit_m(match2d.wrap(math.atan2(p[1] - o[1], p[0] - o[0]) - pose[2]))]
    match2d.ScanTracker.scan = scan

ARMS = {'h12': (1.2, None), 'h16': (1.6, None), 'h16g21': (1.6, 2.1)}   # speed, CarConfig.grip_accel (measured >= 2.1)
OPPS = tuple(os.environ.get('OPPS', 'friday17,friday30,typical,strong_short,strong_tall').split(','))


def one(job):
    seed, arm, opp = job
    speed, grip = ARMS[arm]
    kw = dict(seed=seed, lidar_range=12., hunter_sees_blocks=True, block_layout='pinwheel', hunter_spawn_yaw=None)
    if opp in ('friday17', 'friday30'):
        cfg = MatchConfig(evader_model=opp, **kw)
    else:
        prof = EVADER_PROFILES[opp]
        cfg = MatchConfig(evader_model='diff', evader_kwargs=dict(prof, hide_seed=seed * 7919 + 3), **kw)
        cfg.evader = match2d.diff_car()
        cfg.evader.max_speed = 1.0 if opp == 'typical' else 1.35
        cfg.evader.accel = max(cfg.evader.accel, cfg.evader.max_speed)
        cfg.evader_tall = cfg.hunter_tall = opp == 'strong_tall'
    cfg.hunter = CarConfig(max_speed=speed, grip_accel=grip)
    m = Match(cfg, hunter_factory=lambda car: H.Hunter(length=car.length, width=car.width))
    t0 = time.time()
    res = m.run()
    return dict(seed=seed, arm=arm, opp=opp, result=res, win=res.startswith('hunter_wins') or res == 'evader_out_of_bounds',
                tag=res == 'hunter_wins_hit', t_end=round(m.t, 1), discovered=m.discovered,
                t_shot=round(m.shots[0][0], 1) if m.shots else None, n_shots=len(m.shots),
                contacts_hunter=m.contacts_by.get('hunter', 0), contacts_evader=m.contacts_by.get('evader', 0),
                hunter_oob=res == 'hunter_out_of_bounds', wall=round(time.time() - t0, 1))


if __name__ == '__main__':
    out, first, n = sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
    procs = int(sys.argv[5]) if len(sys.argv) > 5 else 4
    jobs = [(s, a, o) for o in OPPS for s in range(first, first + n) for a in os.environ.get('ARMS', ','.join(ARMS)).split(',')]
    with mp.Pool(procs) as p, open(out, 'w') as f:
        for r in p.imap_unordered(one, jobs, chunksize=1):
            f.write(json.dumps(r) + '\n'); f.flush()
