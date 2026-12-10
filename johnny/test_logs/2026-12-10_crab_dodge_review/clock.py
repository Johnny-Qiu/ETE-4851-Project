import sys,pathlib,math
R=pathlib.Path(sys.argv[1]);sys.path.insert(0,str(R/'simulation/trader2d'))
import realcar as rc
from trader2d import TraderConfig
def run(seed,carclock):
    r=rc.RealCarRun(TraderConfig(seed=seed,blocks='proposal',traffic=True),rc.MODES['fri_pass_v5'])
    nav=r.nav;pp=nav.pass_planner;st=dict(t0=None,last=-1e9);resets=[];starts=[];ready=[0,0];blk=[0]
    sg,step,latch,cmd=nav.set_goal,pp.step,pp.latch,nav.f.command
    def accept():
        if st['t0'] is None or r.t-st['last']>10:
            resets.append(round(r.t,1));st['t0']=r.t
        st['last']=r.t
    fsg=nav.f.set_goal
    def set_goal(g): accept();return fsg(g)
    nav.f.set_goal=set_goal
    def c(*a,**k):
        o=cmd(*a,**k)
        if o[2]=='DRIVING':
            st['last']=r.t
            ready[1]+=1; mt=r.t-st['t0']; ready[0]+= mt>=20; blk[0]+= (mt>=20 and mt<pp.latched_until)
        return o
    nav.f.command=c
    m=lambda t:(t-st['t0']) if carclock else t
    def s(t,*a):
        n=pp.passes;o=step(m(t),*a)
        if pp.passes>n:starts.append(round(t,1))
        return o
    pp.step=s;pp.latch=lambda t:latch(t) if t<0 else latch(t)
    def l(t):
        # step() calls self.latch with the clock it was given; FollowerNav calls it with run time
        return latch(t)
    pp.latch=l
    if carclock:
        import types
        orig=nav.command
        real_latch=latch
        def l2(t):
            return real_latch(m(r.t))
        pp.latch=l2
    x=r.run()
    return dict(seed=seed,clock='car' if carclock else 'bench',resets=resets,starts=starts,open_pct=round(100*ready[0]/max(1,ready[1])),latch_blocked=blk[0],trades=x['trades'],time=x['time_s'],passed=x['passed'])
for s in map(int,sys.argv[2:]):
    for c in(False,True):print(run(s,c),flush=True)
