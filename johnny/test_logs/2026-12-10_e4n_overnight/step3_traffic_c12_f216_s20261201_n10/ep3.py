"""ep3.py <batch dir>: Step 3 contact episodes with our speed/state and the touching trader's relative motion (owner ete-4851-40)."""
import json,glob,math,sys,bisect
from pathlib import Path
for d in sorted(glob.glob(sys.argv[1]+'/trader_*')):
    d=Path(d);r=json.loads((d/'result.json').read_text());cc=r.get('contact_classes') or {}
    if not cc.get('episodes'):continue
    tr=json.loads((d/'trace.json').read_text())
    S=tr['samples'];ts=[s['t'] for s in S]
    rs=next((x['referee_start_s'] for x in tr['referee'] if x.get('referee_start_s') is not None),None)
    sc=json.loads((d/'scenario.json').read_text())
    trs=sc.get('traders',[])
    print(d.name,'steps',cc['steps'],'rs',rs, 'sample keys',list(S[0].keys())[:12] if d.name.endswith('04_seed20261201_traffic') else '')
    for e in cc['episodes']:
        t=e['start_t'];i=min(bisect.bisect_left(ts,t),len(S)-1);s=S[i]
        x,y,yaw=s.get('x'),s.get('y'),s.get('yaw')
        # trader pose from keyframes (referee seconds)
        info=[]
        for k,cfg in enumerate(trs):
            if 'ScriptedTrader%d'%k not in e['aliases']:continue
            kf=cfg['keyframes'];now=t-rs
            for a,b in zip(kf,kf[1:]):
                if a[0]<=now<=b[0]:
                    f=(now-a[0])/max(b[0]-a[0],1e-9);px=a[1]+f*(b[1]-a[1]);py=a[2]+f*(b[2]-a[2])
                    vx=(b[1]-a[1])/max(b[0]-a[0],1e-9);vy=(b[2]-a[2])/max(b[0]-a[0],1e-9)
                    dx,dy=x-px,y-py;dist=math.hypot(dx,dy)
                    closing=(vx*dx+vy*dy)/max(dist,1e-9)
                    ov=s.get('v',0);ox,oy=ov*math.cos(yaw),ov*math.sin(yaw);us_to=-(ox*dx+oy*dy)/max(dist,1e-9)
                    info.append(f"we-toward-it {us_to:+.2f} | T{k}({cfg.get('name','')}) at ({px:.2f},{py:.2f}) v=({vx:.2f},{vy:.2f}) toward-us {closing:+.2f} dist {dist:.2f}");break
            else: info.append(f'T{k} static/outside keyframes')
        # our state: last transition with rs+elapsed<=t (+ noted offset)
        st=[q['state'] for q in r.get('transitions',[]) if rs+q['elapsed_s']<=t]
        st2=[q['state'] for q in r.get('transitions',[]) if rs+q['elapsed_s']+3.9<=t]
        print(f"  {e['kind']:11s} t_ref={t-rs:6.1f}-{e['end_t']-rs:6.1f} steps={e['steps']:3d} us=({x:.2f},{y:.2f},yaw {math.degrees(yaw or 0):.0f}) v={s.get('v',0):+.2f} state~{st[-1] if st else '-'}/{st2[-1] if st2 else '-'} | {'; '.join(info)}")
