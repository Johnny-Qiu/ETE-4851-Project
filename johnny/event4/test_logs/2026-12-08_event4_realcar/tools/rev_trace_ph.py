import os, sys, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../../../simulation/trader2d'))
import realcar as rc, os
import robot_navigation.trader as T
T.PRESTAGE_HEADING_RAD = float(os.environ.get("PH", T.PRESTAGE_HEADING_RAD))
from trader2d import TraderConfig, distance
seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
run = rc.RealCarRun(TraderConfig(seed=seed, blocks='proposal'), rc.MODES['car'])
orig = run.step
prev = [None]
def step():
    ok = orig()
    car = run.car
    if run.nav.goal is not None and car.v < -.03:
        st = run.next_staging()
        d = distance(car.pose, st) if st else None
        key = (run.state, run.nav.f.state, run.nav.f.tight, run.nav.f.retries)
        if key != prev[0]:
            print(f"{run.t:7.2f} {run.state:22s} fstate={run.nav.f.state} tight={run.nav.f.tight} retries={run.nav.f.retries} v={car.v:+.2f} pose=({car.pose[0]:.2f},{car.pose[1]:.2f},{car.pose[2]:.2f}) goal={run.nav.goal} d_stage={d:.2f}")
            prev[0] = key
    else:
        prev[0] = None
    return ok
run.step = step
s = run.run()
print(s['fast_reverse_far_m'])
