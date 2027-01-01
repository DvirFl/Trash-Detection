"""Tip error of the field test arm from published servo play, dead band and sag. Monte Carlo, horizontal error in mm.

Play and sag: robonine.com and PMC13087586, one sample each. STS3250 dead band, and the share left after tuning, are estimates.
Printed as: [median, 95th percentile] total, 95th percentile sideways.
"""
import numpy as np
rng=np.random.default_rng(0); N=20000; d=np.radians
U,F,T,H=.32,.30,.173,.431+.0      # shoulder 0.431 m above ground
def fk(yaw,a,b,c):
    p1=a; p2=a+b; p3=a+b+c
    r=U*np.cos(p1)+F*np.cos(p2)+T*np.cos(p3); z=-(U*np.sin(p1)+F*np.sin(p2)+T*np.sin(p3)); return r*np.cos(yaw),r*np.sin(yaw),z
def ik(r):
    wz=-H+T; D=np.hypot(r,wz); el=np.arccos((D*D-U*U-F*F)/(2*U*F)); a=np.arctan2(-wz,r)-np.arctan2(F*np.sin(el),U+F*np.cos(el)); return a,el,np.pi/2-a-el
def run(r,play,ctl,sag_left,loads,k):
    a,b,c=ik(r); q=np.array([0,a,b,c]); e=np.zeros((4,N))
    for j in range(4):
        gravity=j in(1,2)
        e[j]=rng.uniform(-.5,.5,N)*play[j]*(0.15 if gravity else 1)+rng.uniform(-1,1,N)*ctl[j]
        if gravity: e[j]+=np.degrees(loads[j]/k[j])*sag_left*rng.uniform(.5,1,N)
    x0=fk(*q); x=fk(*(q[:,None]+d(e))); h=np.hypot(x[0]-x0[0],x[1]-x0[1])*1000
    return [round(float(np.percentile(h,p)),1) for p in(50,95)], round(float(np.percentile(abs(x[1])*1000,95)),1)
S=.44
for name,play,ctl,k in (('mix',(.82,.35,.82,.82),(S,.2,S,S),(28,182,56,28)),('all 3250, wrist 3215',(.35,.35,.35,.82),(.2,.2,.2,S),(91,182,182,28))):
  for r in(.3,.52):
    L=(0,2.6,1.2)
    print(name,r,'raw, sag not corrected',run(r,play,ctl,1,L,k),'sag corrected to 20%, small control error',run(r,play,tuple(x/3 for x in ctl),.2,L,k))
