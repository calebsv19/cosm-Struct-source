"""Independent scalar section inversion and closed-form beam/arc references.
No native operator, tangent or state imports. Physical rectangle remains fixed.
"""
import math
L=.5;B=.05;DEPTH=.02;E=2e11;Y=2.5e8;H=2e10
I=B*DEPTH**3/12
LEVELS=(0,.5,1,.5,0)

def point_trial(kappa,y,p,q):
 eps=-kappa*y;trial=E*(eps-p);dp=max(abs(trial)-Y-H*q,0)/(E+H);pn=p+math.copysign(dp,trial);return eps,pn,q+dp,E*(eps-pn)

def discrete_history(fibers):
 ys=[DEPTH*((i+.5)/fibers-.5) for i in range(fibers)];A=B*DEPTH/fibers;p=[0.]*fibers;q=p.copy();frames=[]
 for factor in LEVELS:
  M=1100*factor
  def trial(k):
   pts=[point_trial(k,y,a,b) for y,a,b in zip(ys,p,q)];return -sum(A*y*v[3] for y,v in zip(ys,pts)),pts
  lo,hi=-1.,1.
  for _ in range(100):
   k=(lo+hi)/2
   if trial(k)[0]<M:lo=k
   else:hi=k
  k=(lo+hi)/2;_,pts=trial(k);p=[v[1] for v in pts];q=[v[2] for v in pts];elastic=L*sum(A*v[3]**2/(2*E) for v in pts);hardening=L*sum(A*H*x*x/2 for x in q);dissipation=L*sum(A*Y*x for x in q)
  frames.append(dict(kappa=k,points=pts,elastic_j=elastic,hardening_j=hardening,dissipation_j=dissipation,internal_work_j=elastic+hardening+dissipation))
 return frames

def continuous_moment(k):
 if k==0:return 0.
 c=DEPTH/2;a=min(c,Y/(E*k));Et=E*H/(E+H);C=E*Y/(E+H)
 return 2*B*(E*k*a**3/3+Et*k*(c**3-a**3)/3+C*(c*c-a*a)/2)

def invert_continuous(M):
 lo,hi=0.,1.
 for _ in range(100):
  mid=(lo+hi)/2
  if continuous_moment(mid)<M:lo=mid
  else:hi=mid
 return (lo+hi)/2

def continuous_history():
 frames=[];peak=0.
 for phase,factor in enumerate(LEVELS):
  M=1100*factor
  if phase<=2:k=invert_continuous(M);peak=max(peak,k)
  else:k=peak+(M-1100)/(E*I)
  c=DEPTH/2;a=min(c,Y/(E*peak)) if peak else c
  # For this declared path unloading is entirely elastic: check this
  # independently rather than assuming an arbitrary reversal is equivalent.
  for j in range(129):
   y=c*j/128;p=max(E*peak*y-Y,0)/(E+H);sigma=E*(k*y-p)
   assert abs(sigma)<=Y+H*p+1e-6
  A=E*k-E*E*peak/(E+H);C=E*Y/(E+H)
  elastic=B*L/E*((E*k)**2*a**3/3+A*A*(c**3-a**3)/3+A*C*(c*c-a*a)+C*C*(c-a))
  plastic_int=(E*peak*(c*c-a*a)/2-Y*(c-a))/(E+H)
  square_int=((E*peak)**2*(c**3-a**3)/3-E*peak*Y*(c*c-a*a)+Y*Y*(c-a))/(E+H)**2
  dissipation=2*B*L*Y*plastic_int;hardening=B*L*H*square_int
  frames.append(dict(kappa=k,elastic_j=elastic,hardening_j=hardening,dissipation_j=dissipation,internal_work_j=elastic+hardening+dissipation))
 return frames

def arc(k,s):
 if abs(k)<1e-12:return [0.,0.,k*s]
 return [math.sin(k*s)/k-s,2*math.sin(k*s/2)**2/k,k*s]

def polygon(k,members,station):
 h=L/members;count=round(station/h);x=sum(h*math.cos(k*h*(i+.5)) for i in range(count));y=sum(h*math.sin(k*h*(i+.5)) for i in range(count));return [x-station,y,k*station]

def elastic(factor,station,fibers=None):
 inertia=I if fibers is None else sum((DEPTH*((i+.5)/fibers-.5))**2*B*DEPTH/fibers for i in range(fibers));P=100*factor;return [0.,P*station**2*(3*L-station)/(6*E*inertia),P*station*(2*L-station)/(2*E*inertia)]
