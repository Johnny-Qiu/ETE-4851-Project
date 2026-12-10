"""Car-mode gates with the controller:=simple prestage heading overridden: PHS=0.8 python gates_phs.py --seeds 20 --modes car"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../../../simulation/trader2d'))
import realcar as rc
import robot_navigation.trader as T
if os.environ.get("PHS"):
    rc.PRESTAGE_HEADING_SIMPLE_RAD = T.PRESTAGE_HEADING_SIMPLE_RAD = float(os.environ["PHS"])
from gates_ph import report
if __name__ == '__main__':
    print('PHS', rc.PRESTAGE_HEADING_SIMPLE_RAD)
    report(rc.main(sys.argv[1:]))
