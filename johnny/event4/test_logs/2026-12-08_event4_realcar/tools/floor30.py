import sys
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gates_ph import rc, report
# all_stall20 car, but the request is raised to >= 0.25 m/s before the stall (= a 0.25 m/s command floor in event_node/base)
rc.MODES['floor30'] = rc.RealCarConfig(stall_speed=0., min_speed=.30)
if __name__ == '__main__':
    report(rc.main(sys.argv[1:]))
