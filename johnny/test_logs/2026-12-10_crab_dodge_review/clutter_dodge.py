import sys,gzip,json,math,pathlib
R=pathlib.Path(sys.argv[1])
for p in('robot_navigation','robot_perception'):sys.path.insert(0,str(R/'ros2_ws/src'/p))
from robot_navigation.pass_planner import CrabDodge
from robot_perception.tracking import ClutterFilter
D=R/'johnny/test_logs/2026-12-09_j30_hunter_ground_clutter'
rows=[json.loads(l) for l in gzip.open(D/'j36_tracks_car_still.jsonl.gz','rt')]
t0=rows[0]['t']; rows=[r for r in rows if 5<=r['t']-t0<90]
print('scans',len(rows),'keys',sorted(rows[0]['msg']['tracks'][0]))
for filt in(False,True):
  for b in(-30,-20,-10,0,10,20,30):
    f=ClutterFilter(); d=CrabDodge([],[]); a=math.radians(b); goal=(9*math.cos(a),9*math.sin(a),a)
    trig=0; starts=0; act=0
    for r in rows:
        tr=[k for k in r['msg']['tracks'] if not k.get('known_post')]
        if filt: tr=[k for k in f.filter(r['msg']['stamp'],r['msg']['tracks']) if not k.get('known_post')]
        t=r['t']-t0; d.update_tracks(t,tr); pose=(0.,0.,a)
        trig+=d.pp._strict_case(pose,goal,1.0,d.rivals(t,pose))
        # each scan judged alone: would a dodge START now from a fresh planner?
        q=CrabDodge([],[]); q.update_tracks(t,tr)
        starts+= q.command(t,60.,pose,1.0,goal,1.0,0.,False) is not None
    print(f'filter {filt!s:5} goal bearing {b:+3d}: trigger true {100*trig/len(rows):5.1f} %  dodge would start {100*starts/len(rows):5.1f} % of scans')
