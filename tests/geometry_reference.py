"""Independent elastic corotational incremental potential minimization.
Uses BFGS and quadrature section properties, never native matrices/operators.
"""
import numpy as np,math

def solve(scene,factor,initial=None):
 nodes=scene['nodes'];ids={n['id']:i for i,n in enumerate(nodes)};nd=3*len(nodes);free=np.array([i for i in range(nd) if not nodes[i//3]['fixed'][i%3]]);K=np.zeros((nd,nd));members=[];load=np.zeros(nd)
 profiles={p['id']:p['properties'] for p in scene['material_profiles']};assign={x['target']:x['profile'] for x in scene['material_assignments']}
 for m in scene['members']:
  a,b=[ids[m[k]] for k in ['node_a','node_b']];r=np.array([nodes[b]['x_m']-nodes[a]['x_m'],nodes[b]['y_m']-nodes[a]['y_m']]);L=np.linalg.norm(r);E=profiles[assign[m['id']]]['youngs_modulus_pa'];area=m['width_m']*m['height_m'];I=sum((m['height_m']*((f+.5)/16-.5))**2*area/16 for f in range(16));basic=np.array([[E*area/L,0,0],[0,4*E*I/L,2*E*I/L],[0,2*E*I/L,4*E*I/L]]);at=np.array([3*a,3*a+1,3*a+2,3*b,3*b+1,3*b+2]);members.append((at,r,L,basic));c,s=r/L;J=np.array([[-c,-s,0,c,s,0],[-s/L,c/L,1,s/L,-c/L,0],[-s/L,c/L,0,s/L,-c/L,1]]);K[np.ix_(at,at)]+=J.T@basic@J
 for x in scene['loads']:load[3*ids[x['node']]:3*ids[x['node']]+3]=[x[k]*factor for k in ['fx_n','fy_n','mz_nm']]
 W=np.linalg.inv(np.linalg.cholesky(K[np.ix_(free,free)]).T);u=np.zeros(nd) if initial is None else initial.copy();z=np.linalg.solve(W,u[free]);fz=W.T@load[free]
 def evaluate(z):
  u=np.zeros(nd);u[free]=W@z;energy=0;g=np.zeros(nd)
  for at,r,L,basic in members:
   d=u[at];r1=r+d[3:5]-d[:2];l=np.linalg.norm(r1);c,s=r1/l;phi=math.atan2(r[0]*r1[1]-r[1]*r1[0],r@r1);q=np.array([l-L,d[2]-phi,d[5]-phi]);stress=basic@q;energy+=.5*q@stress;J=np.array([[-c,-s,0,c,s,0],[-s/l,c/l,1,s/l,-c/l,0],[-s/l,c/l,0,s/l,-c/l,1]]);g[at]+=J.T@stress
  return energy-fz@z,W.T@g[free]-fz
 value=evaluate(z);inv=np.eye(len(z))
 for iteration in range(10000):
  phi,g=value
  if max(abs(g))<2e-8:break
  direction=-inv@g
  if g@direction>=0:direction=-g;inv=np.eye(len(z))
  alpha=1
  for _ in range(50):
   trial=evaluate(z+alpha*direction)
   if trial[0]<=phi+1e-4*alpha*(g@direction)+1e-12:break
   alpha*=.5
  dz=alpha*direction;dg=trial[1]-g;curv=dz@dg
  if curv>1e-20:
   R=np.eye(len(z))-np.outer(dz,dg)/curv;inv=R@inv@R.T+np.outer(dz,dz)/curv
  z+=dz;value=trial
 assert max(abs(value[1]))<2e-6,(iteration,max(abs(value[1])))
 u=np.zeros(nd);u[free]=W@z;return u,value[0]+load@u

def elastica(P,EI,L=2):
 # Independent inextensible Euler elastica shooting: theta''=P/EI*cos(theta),
 # clamped theta(0)=0 and free moment theta'(L)=0; RK4 integration.
 def integrate(k0):
  v=np.array([0.,k0,0.,0.]);h=L/4000
  def rhs(v):return np.array([v[1],P/EI*math.cos(v[0]),math.cos(v[0]),math.sin(v[0])])
  for _ in range(4000):
   a=rhs(v);b=rhs(v+h*a/2);c=rhs(v+h*b/2);d=rhs(v+h*c);v+=h*(a+2*b+2*c+d)/6
  return v
 lo,hi=-P*L/EI,0
 for _ in range(40):
  mid=(lo+hi)/2;v=integrate(mid)
  if v[1]>0:hi=mid
  else:lo=mid
 return integrate((lo+hi)/2)
