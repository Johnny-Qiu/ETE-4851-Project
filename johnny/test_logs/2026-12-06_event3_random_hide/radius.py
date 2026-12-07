"""Pinwheel radius sweep with the corrected setup: random Hunter spawn heading, coin-flip mirror,
Evader hide_pick=random, car placed facing away from its hide.
    python radius.py <match2d dir> <seeds> <out.json>
"""
import collections
import json
import sys

sys.path.insert(0, sys.argv[1])
import rules_experiments as R  # noqa: E402

if __name__ == '__main__':
    rows = R.sweep(seeds=int(sys.argv[2]), radii_ft=('random', 18, 20, 22, 24),
                   extra=dict(hide_pick='random'),
                   match_kw=dict(hunter_spawn_yaw=None, coin_flip=True, face_hide='away'))
    json.dump(rows, open(sys.argv[3], 'w'))
    for lay in ('random', 18, 20, 22, 24):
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
