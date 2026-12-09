import json,sys,collections
for seed in ('01','02'):
    p=f'/opt/agv-lyrical/runs/event4_e4n_smoke/trader_{seed}_seed20261201/result.json'
    r=json.load(open(p));tr=r['transitions']
    end=r['referee'].get('elapsed_s') if isinstance(r.get('referee'),dict) else None
    print('seed',seed,'end',end,'outcome',r['outcome'])
    tot=collections.Counter();n=0;rows=[]
    for i,t in enumerate(tr):
        nxt=tr[i+1]['elapsed_s'] if i+1<len(tr) else (end or t['elapsed_s'])
        d=nxt-t['elapsed_s'];tot[t['state']]+=d;rows.append((round(t['elapsed_s'],1),t['state'],round(d,1),t['result']))
    for k,v in tot.most_common():print(f'  {k:18s}{v:7.1f}')
    print('  GO_TO_POST legs:',[(a,c) for a,s,c,_ in rows if s=='GO_TO_POST'], 'n transitions',len(tr))
    print('  states seq tail:',[(a,s,c) for a,s,c,_ in rows[-14:]])
