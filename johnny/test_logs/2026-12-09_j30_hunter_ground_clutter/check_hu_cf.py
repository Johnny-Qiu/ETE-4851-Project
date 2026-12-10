"""Why did 3 of 12 laptop_1209_hu_cf runs end by the stationary-minute rule? Reads the CoppeliaSim traces (read-only).

    python3 check_hu_cf.py /opt/agv-lyrical/runs/event3_friday_laptop_1209_hu_cf/*/trace.json

RESET = the scripted Evader jumped > 0.3 m between two samples or lost its hide time after parking: opponent.lua
restarts it when the bridge drops the referee authority (no referee message for 0.3 s wall time). The referee then
calls a stationary-minute violation, whatever our Hunter or the clutter filter did.
tracked = tracker messages after 60 s with a track within 0.6 m of the Evader (a low number is NOT proof of the
filter: the Evader is also out of view or behind cover; compare with a filter-off run of the same seed).
"""
import json
import math
import sys


def check(trace):
    refs = trace['referee']
    start = next((r['referee_start_s'] for r in refs if r.get('referee_start_s') is not None), 0.)
    verdict = next((r for r in refs if r.get('referee_result')), {})
    opp = [o for o in trace['opponent'] if o['time'] >= start and o.get('active')]
    resets = []
    for a, b in zip(opp, opp[1:]):
        jump = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
        if (jump > .3 and b['time'] - a['time'] < .2) or (a.get('hide_s') is not None and b.get('hide_s') is None):
            resets.append((round(b['time'] - start, 2), round(jump, 2)))
    seen = total = 0
    i = 0
    for m in trace.get('tracker', []):
        if m['stamp'] < start + 60. or not opp:
            continue
        while i + 1 < len(opp) and opp[i + 1]['time'] <= m['stamp']:
            i += 1
        total += 1
        seen += any(math.hypot(k['x'] - opp[i]['x'], k['y'] - opp[i]['y']) < .6 for k in m['tracks'])
    return dict(result=verdict.get('referee_result'), at_s=verdict.get('elapsed_s'), hide_s=verdict.get('time_to_hide_s'),
                discovery_s=verdict.get('first_discovery_s'), resets=resets, tracked=f'{seen}/{total}')


if __name__ == '__main__':
    for path in sys.argv[1:]:
        with open(path) as f:
            r = check(json.load(f))
        print(path.replace('\\', '/').split('/')[-2], 'RESET' if r['resets'] else 'no reset', r)
