"""Reverse trace for one seed in any realcar mode: MODE=car_drift4 python rev_trace_mode.py 20"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../../../simulation/trader2d'))
import realcar as rc
from trader2d import TraderConfig, distance
seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
run = rc.RealCarRun(TraderConfig(seed=seed, blocks='proposal'), rc.MODES[os.environ.get('MODE', 'car_drift4')])
orig = run.step
prev = [None]
def step():
    ok = orig()
    car = run.car
    if car.v < -.03:
        st = run.next_staging()
        d = distance(car.pose, st) if st else float('nan')
        f = getattr(run.nav, 'f', None)
        key = (run.state, getattr(f, 'state', None), getattr(f, 'retries', None), run.nav.goal)
        if key != prev[0]:
            print(f"{run.t:7.2f} {run.state:24s} f={getattr(f,'state',None)} retries={getattr(f,'retries',None)} v={car.v:+.2f} "
                  f"true=({car.pose[0]:.2f},{car.pose[1]:.2f},{car.pose[2]:.2f}) goal={run.nav.goal} d_stage={d:.2f}")
            prev[0] = key
    else:
        prev[0] = None
    return ok
run.step = step
s = run.run()
print('route', s['route_reverse_m'], 'far', s['fast_reverse_far_m'])
