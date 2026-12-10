"""Every follower set_goal (Trader goal or event_node re-send) with belief vs truth: MODE=car_drift4 python resend_trace.py 20"""
import os, sys, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../../../simulation/trader2d'))
import realcar as rc
from trader2d import TraderConfig
from robot_navigation.goal_follower import Follower
seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
t0, t1 = (float(a) for a in (sys.argv[2:4] if len(sys.argv) > 3 else (0, 1e9)))
run = rc.RealCarRun(TraderConfig(seed=seed, blocks='proposal'), rc.MODES[os.environ.get('MODE', 'car_drift4')])
orig = Follower.set_goal
def sg(self, goal):
    if t0 <= run.t <= t1:
        b = run.loc.map_pose(run.odom); c = run.car.pose
        print(f"{run.t:7.2f} {str(run.state):22s} prev={self.state:10s} goal=({goal[0]:.2f},{goal[1]:.2f},{goal[2] if goal[2] is None else round(goal[2],2)}) "
              f"belief=({b[0]:.2f},{b[1]:.2f},{b[2]:.2f}) d_b={math.hypot(goal[0]-b[0],goal[1]-b[1]):.2f} err={math.hypot(b[0]-c[0],b[1]-c[1]):.2f} yawerr={b[2]-c[2]:+.2f}")
    orig(self, goal)
Follower.set_goal = sg
s = run.run()
print('route', s['route_reverse_m'])
