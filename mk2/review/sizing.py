"""Sizes the shoulder for payload and reach. Own weight is scaled so 5 kg at 0.85 m gives the 103 N·m used before."""
import math
g=9.81
# own weight calibrated so that 5 kg at 0.85 m gives the earlier 103 N·m hold
def arm(pay,reach,f=1.0,acc=None):
    L1=.47*reach;L2=.42*reach
    s=.9*pay**.55*reach
    pts=[(s*f,L1/2),(6.7*f,L1),(s*.7*f,L1+L2/2),(1.6*f,L1+L2-.03),(1.3*f,L1+L2+.05),(1.3*f,reach-.03),(pay,reach+.05)]
    hold=sum(m*g*x for m,x in pts);I=sum(m*x*x for m,x in pts);return hold,I,sum(m for m,_ in pts)
lo,hi=.1,1.5
for _ in range(50):
    m=(lo+hi)/2
    if arm(5,.85,m)[0]>103: hi=m
    else: lo=m
f=m; print('weight factor to match 103',round(f,2))
for pay,r in((5,.85),(7,.85),(7,.90),(7,.95),(7,1.0),(10,.85)):
  for ff in (f,1.0):
    h,I,_=arm(pay,r,ff); a=math.radians(100)/.35 if 0 else 2.5   # rad/s2
    mv=h+I*a; motor=mv/100/.75; rms=.75*h/100/.75
    # life, harmonic formula: L=10000*(Tr/Tav)^3*(2000/n); Tav ~ cube-mean 0.75 of hold.. n avg 600 rpm
    Tav=.8*h; life=10000*(178/Tav)**3*(2000/600)
    w=math.radians(90); E=.5*I*w*w; Er=.5*9.5*w*w
    print(pay,r,'heavy' if ff==1 else 'light','hold',round(h),'I',round(I,1),'moving',round(mv),'/281 avg',round(h/281,2),'/433 rep',round(mv/433,2),'motor hold',round(h/75,2),'move',round(motor,2),'brake need x1.5',round(h*1.5/100,2),'life h',round(life),'E',round(E),round(Er))
