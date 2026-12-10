import sys,math,pathlib
R=pathlib.Path(sys.argv[1]);sys.path.insert(0,str(R/'ros2_ws/src/robot_navigation'))
from robot_navigation.pass_planner import CrabDodge
# oncoming robot 0.8 m/s, passes 0.3 m to our side; goal 10 m ahead; the rival never reacts. No reflex modelled.
for crab in(True,False):
  for hd in(0,10,20,30):
    d=CrabDodge([],[]);x=y=0.;th=math.radians(hd);t=0.;used=0;mx=0;end=None;mind=9
    while t<14:
        rx=6-.8*t;d.update_tracks(t,[dict(x=rx,y=.3,vx=-.8,vy=0.,yaw=math.pi,length=.45,width=.3)])
        o=d.command(t,60+t,(x,y,th),1.,(10.,0.,0.),1.,0.,False)
        if o is None:
            if used:end=(round(t,1),round(x,1),round(y,2));break
            v,k,vy=1.,0.,0.
        else:v,k,vy=o;used+=1
        if not crab:vy=0.
        x+=(v*math.cos(th)-vy*math.sin(th))*.05;y+=(v*math.sin(th)+vy*math.cos(th))*.05
        mx=max(mx,abs(y));mind=min(mind,math.hypot(x-rx,y-.3));t+=.05
    print('base crab',crab,'heading off goal line',hd,'deg: dodge ends at (t,x,y)',end,'state',d.pp.state,'aborts',d.pp.aborts,'max off line',round(mx,2),'closest centre gap',round(mind,2))
