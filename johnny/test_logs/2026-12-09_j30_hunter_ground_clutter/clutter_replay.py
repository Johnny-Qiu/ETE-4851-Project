"""Replay J36 tracker output through ClutterFilter (car still at the origin). usage: replay.py <tracking.py dir> [k=v ...]"""
import gzip, json, math, sys
sys.path.insert(0, sys.argv[1])
from tracking import ClutterFilter
kw = {k: float(v) for k, v in (a.split('=') for a in sys.argv[2:])}
rows = [json.loads(l) for l in gzip.open('j36_tracks_car_still.jsonl.gz', 'rt')]
t0 = rows[0]['t']; MARK = 91.7
def run(f):
    ids_pre, conc_pre, post = set(), [], []
    for r in rows:
        t = r['t'] - t0
        tr = [k for k in r['msg']['tracks'] if not k['known_post']]
        out = f(t, tr) if f else tr
        if t < MARK:
            ids_pre |= {k['id'] for k in out}; conc_pre.append((t, len(out)))
        else:
            post.append((t, out))
    late = [n for t, n in conc_pre if t > 30]
    print(f'  0-91.7 s: {len(ids_pre)} ids reported; concurrent max {max(n for _, n in conc_pre)}, mean after 30 s '
          f'{sum(late)/len(late):.2f}, max after 30 s {max(late)}; ids after 30 s {len({k for k in ids_pre})}')
    # Johnny: walking in from ~10 m at 91.7 s; report first reported track inside 9.6 m that is moving, and its range
    first = next(((t, math.hypot(k['x'], k['y']), k['id']) for t, out in post for k in out
                  if math.hypot(k['vx'], k['vy']) > .3 and math.hypot(k['x'], k['y']) < 9.6 and k['moving_for'] > .2), None)
    cover = sum(1 for t, out in post if 100 < t < 160 and any(5 < math.hypot(k['x'], k['y']) < 9.6 or
                                                           math.hypot(k['vx'], k['vy']) > .4 for k in out))
    print(f'  Johnny: first moving track inside 9.6 m: {first}; messages 100-160 s with a candidate: {cover}')
    return ids_pre
print('raw'); run(None)
cf = ClutterFilter(**kw)
print('filtered', kw); ids = run(lambda t, tr: cf.filter(t, (0., 0., 0.), tr))
print('  counts', cf.counts, ' surviving pre ids', sorted(ids)[:30])
