"""O9 crab gate: trader2d realcar fri (off) vs fri_crab (car glue, referee clock, hold + J40 drift), paired RNG,
traffic, wait_clear 3.0, seeds 0-39 + 100-139. One JSON line per heat to out/gate.jsonl."""
import json, os, sys, pathlib, multiprocessing as mp
HERE = pathlib.Path(__file__).resolve().parent
SRC = HERE / 'src'
for p in ('simulation/trader2d', 'simulation/coppeliasim/runtime', 'ros2_ws/src/robot_navigation', 'ros2_ws/src/robot_perception',
          'ros2_ws/src/robot_hardware', 'ros2_ws/src/robot_bringup', 'simulation/match2d'):
    sys.path.insert(0, str(SRC / p))


def one(job):
    import realcar
    from trader2d import TraderConfig
    seed, mode = job
    r = realcar.RealCarRun(TraderConfig(seed=seed, blocks='proposal', traffic=True), realcar.MODES[mode])
    s = r.run()
    d = getattr(r.nav, 'dodge', None)
    s.update(seed=seed, arm=mode, passing_steps=r.nav.passing_steps,
             pass_timeouts=getattr(getattr(r.nav, 'pass_planner', None), 'timeouts', 0),
             unpredictable=getattr(d, 'unpredictable', 0))
    return s


if __name__ == '__main__':
    jobs = [(s, m) for s in list(range(40)) + list(range(100, 140)) for m in [a.strip() for a in os.environ.get('ARMS', 'fri,fri_crab').split(',')]]
    out = HERE / 'out' / 'gate.jsonl'
    done = set()
    if out.exists():
        done = {(json.loads(l)['seed'], json.loads(l)['arm']) for l in out.read_text().splitlines() if l.strip()}
    with mp.Pool(int(os.environ.get('WORKERS', '4'))) as pool, out.open('a') as f:
        for s in pool.imap_unordered(one, [j for j in jobs if j not in done]):
            f.write(json.dumps(s, default=str) + '\n'); f.flush()
