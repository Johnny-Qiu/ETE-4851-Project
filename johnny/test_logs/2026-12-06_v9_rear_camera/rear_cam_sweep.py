"""Evader v9 step 1: rear camera in match2d. v8.2 pinwheel baseline (20 ft, coin flip, random Hunter heading, car
placed facing away from its random hide) with the rear-camera chaser detector off vs on.
    python rear_cam_sweep.py <match2d dir> <seeds> [variant ...]     (variants: off, on, on_w1, ... see VARIANTS)
Rows go to rows_<variant>.json next to this file.
"""
import collections, json, math, os, sys

sys.path.insert(0, sys.argv[1])
import rules_experiments as R  # noqa: E402
from match2d import RearCamConfig  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
EXTRA = dict(hide_pick='random')
BASE_KW = dict(hunter_spawn_yaw=None, coin_flip=True, face_hide='away')
VARIANTS = {
    'off': None,
    'on': RearCamConfig(),
    'on_w1': RearCamConfig(vel_window_s=1.0),
    'on_ideal': RearCamConfig(row_sigma_px=0., pitch_sigma_deg=0., bearing_sigma_deg=0., clearance_m=0., p_detect=1.,
                              latency_s=0., range_m=10.),
}


def sign_p(a, b):
    n, k = a + b, min(a, b)
    if n == 0:
        return 1.
    return min(1., 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n)


def summary(name, rows):
    out = [f'{name:9s}']
    for o in ('typical', 'strong'):
        rs = [r for r in rows if r['opp'] == o]
        w = sum(r['win'] for r in rs)
        out.append(f'{o} {w}/{len(rs)} ({100 * w / len(rs):.0f}%)')
    rule = sum('rule' in r['result'] for r in rows)
    out.append(f'rule losses {rule}')
    print(' | '.join(out))
    print('   results:', dict(collections.Counter(r['result'] for r in rows)))


if __name__ == '__main__':
    seeds = int(sys.argv[2])
    names = sys.argv[3:] or ['off', 'on']
    allrows = {}
    for name in names:
        kw = dict(BASE_KW, rear_cam=VARIANTS[name])
        rows = R.sweep(seeds=seeds, radii_ft=(20,), extra=EXTRA, match_kw=kw)
        allrows[name] = rows
        json.dump(rows, open(os.path.join(HERE, f'rows_{name}.json'), 'w'))
        summary(name, rows)
    base = allrows.get('off')
    for name in names:
        if base is None or name == 'off':
            continue
        for o in ('typical', 'strong', None):
            pairs = [(x, y) for x, y in zip(allrows[name], base) if o is None or x['opp'] == o]
            a = sum(x['win'] and not y['win'] for x, y in pairs)
            b = sum(y['win'] and not x['win'] for x, y in pairs)
            print(f'{name} vs off [{o or "all"}]: only {name} {a}, only off {b}, sign test p = {sign_p(a, b):.3f}')
