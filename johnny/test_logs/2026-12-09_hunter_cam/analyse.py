import json, math, sys, collections
rows = [json.loads(l) for l in open(sys.argv[1])]
by = collections.defaultdict(dict)
for r in rows:
    by[(r['opp'], r['lidar'])].setdefault(r['arm'], {})[r['seed']] = r
def p(x, y):
    n = x + y
    return 1.0 if n == 0 else min(1., 2 * sum(math.comb(n, i) for i in range(min(x, y) + 1)) / 2 ** n)
for key, arms in by.items():
    off = arms['off']
    print(key, 'n=%d' % len(off), 'off wins %d' % sum(r['win'] for r in off.values()))
    for a, rs in arms.items():
        if a == 'off': continue
        seeds = sorted(set(off) & set(rs))
        g = sum(rs[s]['win'] and not off[s]['win'] for s in seeds); l = sum(off[s]['win'] and not rs[s]['win'] for s in seeds)
        fa = [rs[s]['t_end'] for s in seeds if rs[s]['win'] and off[s]['win']]; fo = [off[s]['t_end'] for s in seeds if rs[s]['win'] and off[s]['win']]
        print(f"  {a}: wins {sum(rs[s]['win'] for s in seeds)}/{len(seeds)}  gained {g} lost {l}  p={p(g, l):.3f}"
              f"  mean time to win (both won) {sum(fa)/max(1,len(fa)):.1f} vs off {sum(fo)/max(1,len(fo)):.1f}  cam tracks {sum(r['cam_ticks'] or 0 for r in rs.values())}")
