"""summ.py <test_logs folder>: one-line-per-heat + totals from saved result.json and report.txt (owner ete-4851-40)."""
import json,re,sys,glob,statistics as st
from pathlib import Path
d=Path(sys.argv[1]);rep=(d/'report.txt').read_text()
gaps={};dock={}
for line in rep.splitlines():
    m=re.match(r'(trader_\S+): .*beep_gaps=\[([^\]]*)\].*dock_mean_speed=\[([^\]]*)\]',line)
    if m:
        gaps[m[1]]=[float(x) for x in m[2].split(',') if x.strip()]
        dock[m[1]]=[float(x) for x in m[3].split(',') if x.strip() and not x.strip().startswith("'")]
rows=[]
bt={}
try:
    for x in json.load(open(d/'result.json')).get('runs',[]):bt[x['name']]=x.get('time_used_s')
except Exception:pass
for f in sorted(glob.glob(str(d/'trader_*/result.json'))):
    r=json.loads(open(f).read());n=Path(f).parent.name
    ref=r.get('referee') or {}
    tr=len(ref.get('referee_visited') or [])
    cc=(r.get('contact_classes') or {}).get('steps')
    rows.append((n,tr,r.get('outcome'),r.get('collision_steps'),r.get('time_used_s',bt.get(n)),gaps.get(n),cc,(r.get('e4n_base') or {}).get('floor_mps')))
    print(n,'trades',tr,'outcome',r.get('outcome'),'contacts',r.get('collision_steps'),'time',r.get('time_used_s',bt.get(n)),'gaps',gaps.get(n),'classes',cc,'floor',rows[-1][-1])
t=[round(x[4],1) for x in rows if x[4] is not None];g=[v for x in rows for v in (x[5] or [])]
print('N',len(rows),'trades',sum(x[1] for x in rows),'/',4*len(rows),'4-trade heats',sum(x[1]==4 for x in rows),'exited',sum(str(x[2]).startswith('exited') for x in rows),'contact heats',sum((x[3] or 0)>0 for x in rows))
if t:print('time_used_s min/median/max',min(t),st.median(t),max(t),'over 180:',sum(v>180 for v in t))
if g:print('beep gaps n',len(g),'min',min(g),'median',st.median(g),'max',max(g),'<0.03:',sum(v<.03 for v in g))
dv=[v for x in dock.values() for v in x]
if dv:print('dock mean speed min/max',min(dv),max(dv))
