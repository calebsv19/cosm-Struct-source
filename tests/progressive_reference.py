"""Independent small-frame energy minimization and quadrature mass reference.
No native assembly, constitutive state, matrices, or operators are imported.
"""
import math
import numpy as np
from joint_failure_reference import reference

def run(scene,factor,pre):
 B,V,E,Y,H,free,load=reference(scene,[0],1,assembled=True);nd=len(load);M=np.zeros((nd,nd));nodes=scene['nodes'];ids={n['id']:i for i,n in enumerate(nodes)};physical=3*len(nodes)
 # Four-point exact quadrature of linear axial / cubic Hermite bending shapes.
 pts,weights=np.polynomial.legendre.leggauss(4)
 for member in scene['members']:
  a,b=[ids[member[k]] for k in ('node_a','node_b')];dx=nodes[b]['x_m']-nodes[a]['x_m'];dy=nodes[b]['y_m']-nodes[a]['y_m'];L=math.hypot(dx,dy);c,s=dx/L,dy/L;T=np.zeros((6,nd))
  for end,n in enumerate((a,b)):
   T[3*end,3*n:3*n+2]=[c,s];T[3*end+1,3*n:3*n+2]=[-s,c];T[3*end+2,physical+end if member['id']==scene['joint_comparison']['member'] else 3*n+2]=1
  for xi,w in zip(pts,weights):
   t=(xi+1)/2;N=np.array([[1-t,0,0,t,0,0],[0,1-3*t*t+2*t**3,L*(t-2*t*t+t**3),0,3*t*t-2*t**3,L*(-t*t+t**3)]])@T
   M+=w*L/2*scene['dynamics']['density_kg_m3']*member['width_m']*member['height_m']*(N.T@N)
 for i,m in enumerate(scene['dynamics']['added_mass_kg']):M[3*i,3*i]+=m;M[3*i+1,3*i+1]+=m
 dt=scene['dynamics']['dt_s'];alpha=scene['dynamics']['alpha_m_per_s'];C=alpha*M;u=pre['u'].copy();v=np.zeros(nd);p=pre['full_p'].copy();q=pre['full_q'].copy();F=factor*load;released=[0];events=[dict(tick=0,removed=.5*pre['joint_moment'][0]**2/E[-2])];B[-2]=0
 def eval_material(x):
  eps=B@x;trial=E*(eps-p);over=np.maximum(np.abs(trial)-Y-H*q,0);dp=over/(E+H);stress=trial-E*np.sign(trial)*dp
  for j in released:stress[-2+j]=0;dp[-2+j]=0
  return eps,stress,dp,np.sign(trial),over
 def internal(x):return B.T@(V*eval_material(x)[1])
 a=np.zeros(nd);a[free]=np.linalg.solve(M[np.ix_(free,free)],(F-internal(u)-C@v)[free]);samples={0:dict(u=u.copy(),v=v.copy(),a=a.copy(),q=q.copy(),p=p.copy())}
 secondary=scene['dynamics'].get('secondary');count=round(scene['dynamics']['duration_s']/dt)
 K=B.T@((V*E)[:,None]*B)+4/dt**2*M+2/dt*C;W=np.linalg.inv(np.linalg.cholesky(K[np.ix_(free,free)]).T)
 for tick in range(1,count+1):
  up=u+dt*v+.25*dt*dt*a;vp=v+.5*dt*a;Af=4/dt**2*M+2/dt*C;rhs=F+4/dt**2*M@up+C@(2/dt*up-vp);z=np.linalg.solve(W,u[free]);CW=B[:,free]@W;AW=W.T@Af[np.ix_(free,free)]@W;fz=W.T@rhs[free]
  def objective(z):
   x=np.zeros(nd);x[free]=W@z;eps,stress,dp,sign,over=eval_material(x);energy=V*(.5*E*(eps-p)**2-.5*over**2/(E+H))
   for j in released:energy[-2+j]=0
   return np.sum(energy)+.5*z@AW@z-fz@z,CW.T@(V*stress)+AW@z-fz
  inv=np.eye(len(free));phi,g=objective(z)
  for iteration in range(100):
   if np.max(np.abs(g))<1e-9:break
   direction=-inv@g;step=1
   for _ in range(40):
    phin,gn=objective(z+step*direction)
    if phin<=phi+1e-4*step*(g@direction)+1e-10:break
    step*=.5
   dz=step*direction;dg=gn-g;curv=dz@dg
   if curv>1e-22:
    R=np.eye(len(free))-np.outer(dz,dg)/curv;inv=R@inv@R.T+np.outer(dz,dz)/curv
   z+=dz;phi,g=phin,gn
  assert np.max(np.abs(g))<2e-7,(tick,np.max(np.abs(g)))
  un=np.zeros(nd);un[free]=W@z;an=4/dt**2*(un-up);vn=vp+.5*dt*an;eps,stress,dp,sign,_=eval_material(un);p+=sign*dp;q+=dp;u,v,a=un,vn,an
  if secondary and len(released)==1 and q[-1]>=secondary['accumulated_plastic_rotation_rad']:
   events.append(dict(tick=tick,removed=.5*stress[-1]**2/E[-1]));released.append(1);B[-1]=0;a=np.zeros(nd);a[free]=np.linalg.solve(M[np.ix_(free,free)],(F-internal(u)-C@v)[free]);K=B.T@((V*E)[:,None]*B)+Af;W=np.linalg.inv(np.linalg.cholesky(K[np.ix_(free,free)]).T)
  samples[tick]=dict(u=u.copy(),v=v.copy(),a=a.copy(),q=q.copy(),p=p.copy(),kinetic=.5*v@M@v)
 return samples,events,M
