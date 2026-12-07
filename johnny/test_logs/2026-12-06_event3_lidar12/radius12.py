"""Pinwheel radius sweep with every LiDAR at 12 m (Johnny 2026-12-06: assume all teams have a 12 m LiDAR like our
RPLIDAR C1). Same setup as ../2026-12-06_event3_random_hide/radius.py (random Hunter heading, coin flip, Evader
hide_pick=random, car facing away from its hide); only the ranges change:
  typical Hunter 6 m 360 deg -> 12 m 360 deg (0.5 s confirm kept); strong front LiDAR 10 m -> 12 m (stereo 8 m kept);
  our Evader's LiDAR 10 m -> 12 m; the Evader's model of the typical Hunter's range 6 m -> 12 m.
    python radius12.py <match2d dir> <seeds> <out.json>
"""
import collections
import json
import sys

sys.path.insert(0, sys.argv[1])
import match2d  # noqa: E402
import rules_experiments as R  # noqa: E402
from match2d import Sensor  # noqa: E402

# Applied at import, so the spawned pool workers (which re-run this module) get them too.
match2d.OPPONENTS['typical']['hunter_sensors'] = (Sensor(12., 360., .5),)
match2d.OPPONENTS['strong']['hunter_sensors'] = (Sensor(12., 180.), Sensor(8., 90.))
R.PER['typical']['hunter_range'] = 12.
LAYS = ('random', 18, 20, 22, 24)

if __name__ == '__main__':
    rows = R.sweep(seeds=int(sys.argv[2]), radii_ft=LAYS, extra=dict(hide_pick='random'),
                   match_kw=dict(hunter_spawn_yaw=None, coin_flip=True, face_hide='away', lidar_range=12.))
    json.dump(rows, open(sys.argv[3], 'w'))
    for lay in LAYS:
        out = [f'{str(lay):>6}']
        for o in ('typical', 'strong'):
            rs = [r for r in rows if r['lay'] == lay and r['opp'] == o]
            out.append(f"{o} {sum(r['win'] for r in rs)}/{len(rs)} ({100 * sum(r['win'] for r in rs) / len(rs):.0f}%)")
        st = collections.defaultdict(list)
        for r in rows:
            if r['lay'] == lay:
                st[r['style']].append(r['win'])
        out.append('styles ' + ' '.join(f'{k}:{round(100 * sum(v) / len(v))}' for k, v in st.items()))
        print(' | '.join(out))
