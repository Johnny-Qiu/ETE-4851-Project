"""Our Hunter with front + rear cameras (camera_gate) vs without, paired seeds (2026-12-09, planner 23:00).

usage: bench.py <match2d dir> <out.json> <first seed> <n seeds> [arms] [opponents]
"""
import json, math, multiprocessing as mp, random, sys, time
from pathlib import Path

M2D = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(M2D))
import match2d                                   # noqa: E402  (adds the ROS package paths)
from match2d import Match, MatchConfig           # noqa: E402
from robot_navigation import hunter as H         # noqa: E402
from robot_navigation.evader import EVADER_PROFILES  # noqa: E402

# Detector per the planner: 1-2 Hz, ~12 m, 72 deg per camera, 20 % misses. Pi: one detector, two cameras -> 1 Hz each.
CAM = dict(rate_hz=1., latency_s=.6, p_near=.8, hfov_deg=72.)
ARMS = {
    'off': None,
    'cam12': dict(CAM, near_m=12., max_m=12.01),
    'cam8': dict(CAM, near_m=8., max_m=8.01),         # pessimistic: the detector only reaches 8 m
}
OPPS = ('typical', 'tall')   # our Evader logic (typical profile); 'tall' = shows over the blocks and sees over them


def one(job):
    seed, arm, opp, lidar = job
    tall = opp == 'tall'
    cams = ARMS[arm]
    if cams is not None:
        cams = dict(cams, target_tall=tall)
    cfg = MatchConfig(seed=seed, lidar_range=lidar, hunter_sees_blocks=True, block_layout='pinwheel',
                      evader_model='ours', evader_kwargs=dict(EVADER_PROFILES['typical'], hide_seed=seed * 7919 + 3),
                      hunter_spawn_yaw=None, evader_tall=tall, hunter_cameras=cams)
    cfg.hunter.max_speed = 1.2
    m = Match(cfg, hunter_factory=lambda car: H.Hunter(length=car.length, width=car.width))
    t0 = time.time()
    res = m.run()
    shots = [(round(t, 2), round(g, 2), bool(v)) for t, g, l, v in m.shots]
    return dict(seed=seed, arm=arm, opp=opp, lidar=lidar, result=res, win=res.startswith('hunter_wins') or res == 'evader_out_of_bounds',
                t_end=m.t, discovered=m.discovered, shots=shots, cam_ticks=m.hunter_cam_tracks,
                gate=(m.hunter_gate.counts if m.hunter_gate else None), wall=round(time.time() - t0, 1))


if __name__ == '__main__':
    out, first, n = sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
    arms = sys.argv[5].split(',') if len(sys.argv) > 5 else list(ARMS)
    opps = sys.argv[6].split(',') if len(sys.argv) > 6 else list(OPPS)
    lidars = [float(x) for x in sys.argv[7].split(',')] if len(sys.argv) > 7 else [12.]
    jobs = [(s, a, o, l) for l in lidars for o in opps for a in arms for s in range(first, first + n)]
    part = Path(out + 'l')
    rows = []
    with mp.Pool(4) as p, part.open('w') as f:
        for r in p.imap_unordered(one, jobs, chunksize=1):
            rows.append(r); f.write(json.dumps(r) + chr(10)); f.flush()
    Path(out).write_text(json.dumps(rows, indent=1))
