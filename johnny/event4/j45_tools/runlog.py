import json, sys
rows = [json.loads(l) for l in open(sys.argv[1])]
print('game keys', list((rows[5].get('game') or {}).keys()))
print('drive keys', list((rows[5].get('drive') or {}).keys()))
print('follower sample', str(rows[150].get('follower'))[:200])
last = None; lt = -9
for r in rows:
    g = r.get('game') or {}; d = r.get('drive') or {}
    k = (g.get('state'), g.get('result'))
    if k != last or r['t'] - lt >= 3:
        print(f"{r['t']:5.1f}s pose {r['pose']} {g.get('state')} | {str(g.get('result'))[:55]} | v {d.get('v')} thr {d.get('throttle')} "
              f"stop {d.get('safety_stop')} clr {d.get('clear_ahead')} beeps {r.get('beeps')}")
        last = k; lt = r['t']
