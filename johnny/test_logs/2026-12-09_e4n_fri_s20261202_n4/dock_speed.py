import json,sys,math
d=sys.argv[1]
t=json.load(open(d+'/trace.json')); r=json.load(open(d+'/result.json'))
tr=r['transitions']; S=t['samples']
def off_for(x):   # trace time where the pose matches the transition pose
    px,py=x['pose'][:2]; best=min(S,key=lambda s:(s['x']-px)**2+(s['y']-py)**2+0.001*abs(s['t']-x['elapsed_s']-4)); return best['t']-x['elapsed_s']
for i,x in enumerate(tr):
    if x['state']!='DOCK' or i+1>=len(tr): continue
    o=off_for(x); a,b=x['elapsed_s']+o,tr[i+1]['elapsed_s']+o
    s=[q for q in S if a<=q['t']<=b]; c=[q for q in t['commands'] if a<=q['t']<=b]
    print(f"DOCK el {x['elapsed_s']:.1f} (offset {o:.2f}): {b-a:.1f} s, v mean {sum(q['v'] for q in s)/max(1,len(s)):.3f} max {max(q['v'] for q in s):.3f}, v in last 0.5 s {[round(q['v'],2) for q in s if q['t']>b-.5][::2]}, cmd v {sorted(set(round(q['v'],2) for q in c))}")
