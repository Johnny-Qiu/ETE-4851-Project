import json
d='/opt/agv-lyrical/runs/event4_e4n_smoke/trader_01_seed20261201/'
t=json.load(open(d+'trace.json'));r=json.load(open(d+'result.json'))
print(t['commands'][0], t['samples'][0], sep='\n')
def win(a,b,name):
    c=[x for x in t['commands'] if a<=x.get('t',x.get('elapsed_s',-1))<=b]
    print(name,len(c), c[len(c)//2] if c else None)
import collections
tr=r['transitions']
for s,e,n in((25.5,38.2,'DOCK'),(38.7,49.0,'UNDOCK'),(49.5,58.0,'DEPART_TURN')):
    print(n,'cmds',[ (round(x['v'],3),round(x['w'],3)) for x in t['commands'] if 'v' in x][:0])
print(r['real_time_factor'],r.get('departure_policy'),r.get('nav_command_range'))
