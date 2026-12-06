"""Compare the fixed best hide with hide_pick='random' on the 20 ft pinwheel (rules_experiments sweep).
    python cmp.py <match2d dir> <seeds> <margin> [<margin> ...]
"""
import collections
import json
import sys

sys.path.insert(0, sys.argv[1])
import rules_experiments as R  # noqa: E402


def summary(name, rows):
    print(f'== {name}')
    for o in ('typical', 'strong'):
        rs = [r for r in rows if r['opp'] == o]
        w = sum(r['win'] for r in rs)
        print(f'  {o}: {w}/{len(rs)} ({100 * w / len(rs):.0f}%)')
    st = collections.defaultdict(list)
    for r in rows:
        st[r['style']].append(r['win'])
    print('  by style %:', {k: round(100 * sum(v) / len(v)) for k, v in st.items()})
    hc = collections.Counter((round(r['hide'][0], 1), round(r['hide'][1], 1)) for r in rows)
    print('  hides:', dict(hc.most_common(10)))
    res = collections.Counter(r['result'] for r in rows)
    print('  results:', dict(res))


if __name__ == '__main__':
    seeds = int(sys.argv[2])
    fair = '--fair' in sys.argv          # random Hunter spawn heading + coin-flip mirror
    if fair:
        sys.argv.remove('--fair')
    face = next((a[7:].lstrip('=') or True for a in sys.argv if a.startswith('--face')), False)   # --face / --face=away
    sys.argv = [a for a in sys.argv if not a.startswith('--face')]
    mkw = dict(hunter_spawn_yaw=None, coin_flip=True) if fair else {}
    if face:
        mkw['face_hide'] = face
    variants = [('best', {})] + [(f'random m={m}', dict(hide_pick='random', hide_pick_margin=float(m)))
                                 for m in sys.argv[3:]]
    allrows = {}
    for name, ex in variants:
        rows = R.sweep(seeds=seeds, radii_ft=(20,), extra=ex, match_kw=mkw)
        allrows[name] = rows
        summary(name, rows)
    base = allrows['best']
    for name in list(allrows)[1:]:
        new = allrows[name]
        a = sum(x['win'] and not y['win'] for x, y in zip(new, base))
        b = sum(y['win'] and not x['win'] for x, y in zip(new, base))
        print(f'{name} vs best: wins only {name} {a}, only best {b}')
    json.dump(allrows, open(__file__.replace('cmp.py', 'cmp_rows' + ('_fair' if fair else '') + (f'_face{face}' if face else '') + '.json'), 'w'))
