"""thu_report.py <saved folder>: Thursday-row per-heat report (owner ete-4851-40): trader_env, trades (all / by 180 s),
EXIT and DONE referee time vs 180 s, contacts by C12 class, close-early / late-skip evidence, beep gaps (report.txt)."""
import json,re,sys,glob,statistics as st
from pathlib import Path
d=Path(sys.argv[1]);gaps={}
rep=d/'report.txt'
if rep.exists():
    for line in rep.read_text().splitlines():
        m=re.match(r'(trader_\S+): .*beep_gaps=\[([^\]]*)\]',line)
        if m:gaps[m[1]]=[float(x) for x in m[2].split(',') if x.strip()]
rows=[]
for f in sorted(glob.glob(str(d/'trader_*/result.json'))):
    r=json.loads(open(f).read());n=Path(f).parent.name;tr=r.get('transitions',[]);ref=r.get('referee') or {}
    beeps=[b for b in ref.get('beeps',[]) if b.get('role')=='trader']
    valid=[b for b in beeps if b.get('valid')]
    by180=sum(b['elapsed_s']<=180 for b in valid)
    ex=next((t['elapsed_s'] for t in tr if t['state']=='EXIT'),None);dn=next((t for t in tr if t['state']=='DONE'),None)
    env=(r.get('trader_env') or {}).get('env') or {}
    envs=sorted({json.dumps(v,sort_keys=True) for v in env.values()})
    cc=(r.get('contact_classes') or {}).get('steps') or {}
    close=[round(t['elapsed_s'],1) for t in tr if 'blocked post' in str(t.get('result',''))]
    skips=[(t['state'],round(t['elapsed_s'],1),t.get('result')) for t in tr if re.search(r'skip|late|exit_by|too late',str(t.get('result','')),re.I)]
    parked=[t for t in json.loads((Path(f).parent/'scenario.json').read_text()).get('traders',[]) if t.get('parked')]
    ppost=parked[0]['order'][0] if parked else None
    pbeep=[(round(b['elapsed_s'],1),b.get('valid')) for b in beeps if ppost and b.get('post')==ppost]
    row=dict(heat=n,trades=len(valid),beeps=len(beeps),by180=by180,exit_s=round(ex,1) if ex else None,done_s=round(dn['elapsed_s'],1) if dn else None,
             done=dn.get('result') if dn else None,contacts=r.get('collision_steps'),classes=cc,env=envs,close_early=close,skips=skips[:3],
             parked=ppost,parked_beeps=pbeep,gaps=gaps.get(n),error=r.get('error'))
    rows.append(row);print(json.dumps(row))
N=len(rows)
if N:
    dn=[x['done_s'] for x in rows if x['done_s'] is not None]
    print(f"N {N} | trades {sum(x['trades'] for x in rows)}/{4*N} | trades by 180 s {sum(x['by180'] for x in rows)}/{4*N} (4/4 in {sum(x['by180']==4 for x in rows)}) "
          f"| exited {sum(str(x['done']).startswith('exited') for x in rows)} | DONE<=180 {sum(v<=180 for v in dn)}/{N} DONE min/med/max {min(dn) if dn else '-'}/{st.median(dn) if dn else '-'}/{max(dn) if dn else '-'} "
          f"| contact heats {sum((x['contacts'] or 0)>0 for x in rows)} | class steps {dict((k,sum(x['classes'].get(k,0) for x in rows)) for k in ('struck','own_traffic','static','unknown'))}")
    g=[v for x in rows for v in (x['gaps'] or [])]
    if g:print(f"beep gaps n {len(g)} min {min(g)} median {st.median(g)} max {max(g)}")
    print('trader_env values seen:',sorted({e for x in rows for e in x['env']}))
