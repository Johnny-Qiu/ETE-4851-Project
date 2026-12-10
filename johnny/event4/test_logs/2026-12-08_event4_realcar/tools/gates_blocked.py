"""car modes with goal_follower's blocked recovery ON (<mode>_bk, blocked_backup_s=BK, default 3.0):
BK=3 PHS=1.2 python gates_blocked.py --seed 65 --modes car_creep_blk,car_creep_blk_bk"""
import sys, os, dataclasses
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../../../simulation/trader2d'))
import realcar as rc
import robot_navigation.trader as T
if os.environ.get("PHS"):
    rc.PRESTAGE_HEADING_SIMPLE_RAD = T.PRESTAGE_HEADING_SIMPLE_RAD = float(os.environ["PHS"])
bk = float(os.environ.get("BK", 3.0))
for name, m in list(rc.MODES.items()):
    if m is not None and m.nav == 'follower':
        rc.MODES[name + '_bk'] = dataclasses.replace(m, follower=dict(m.follower, blocked_backup_s=bk))
from gates_ph import report
if __name__ == '__main__':
    print('PHS', rc.PRESTAGE_HEADING_SIMPLE_RAD, 'BK', bk)
    report(rc.main(sys.argv[1:]))
