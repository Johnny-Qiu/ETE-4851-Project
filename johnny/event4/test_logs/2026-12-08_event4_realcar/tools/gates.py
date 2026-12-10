import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../../../simulation/trader2d'))
import realcar as rc
from trader2d import POLICY
if __name__ == '__main__':
    rows = rc.main(sys.argv[1:])
    for r in rows:
        fails = []
        if max(r['route_reverse_m'].values(), default=0) > POLICY['route_reverse_limit_m']: fails.append('route %.2f' % max(r['route_reverse_m'].values()))
        if max(r['fast_reverse_far_m'].values(), default=0) > POLICY['staging_reverse_zone_m']: fails.append('far %.2f' % max(r['fast_reverse_far_m'].values()))
        if max(r['undock_m'].values(), default=0) > POLICY['reverse_limit_m']: fails.append('undock %.2f' % max(r['undock_m'].values()))
        if not r['passed']:
            print(r['mode'], r['seed'], r['result'], 'trades', r['trades'], 'contacts', r['contacts'], 'restarts', r['restarts'], fails, r['time_s'])
