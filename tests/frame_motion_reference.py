"""Independent vectorized fiber integration and dense nonlinear Newmark reference.
Mass is integrated from displacement shape functions with four-point quadrature,
independently of the native closed-form consistent-mass coefficients.
"""
import numpy as np
import math

def operators(scene):
 nodes=scene['nodes'];nd=3*len(nodes);ids={v['id']:i for i,v in enumerate(nodes)};B=[];V=[];props=[];M=np.zeros((nd,nd));profiles={v['id']:v['properties'] for v in scene['material_profiles']};assign={v['target']:v['profile'] for v in scene['material_assignments']}
 cut=next(i for i,m in enumerate(scene['members']) if m['id']==scene['failure']['member']);gx,gw=np.polynomial.legendre.leggauss(4)
 for e,m in enumerate(scene['members']):
  a,b=[ids[m[k]] for k in ('node_a','node_b')];dx=nodes[b]['x_m']-nodes[a]['x_m'];dy=nodes[b]['y_m']-nodes[a]['y_m'];L=math.hypot(dx,dy);c,s=dx/L,dy/L;T=np.zeros((6,nd))
  for end,n in enumerate((a,b)):T[3*end,3*n:3*n+2]=[c,s];T[3*end+1,3*n:3*n+2]=[-s,c];T[3*end+2,3*n+2]=1
  if e!=cut:
   for x,w in zip(gx,gw):
    t=(x+1)/2;N=np.array([[1-t,0,0,t,0,0],[0,1-3*t*t+2*t**3,L*(t-2*t*t+t**3),0,3*t*t-2*t**3,L*(-t*t+t**3)]])@T;M+=scene['dynamics']['density_kg_m3']*m['width_m']*m['height_m']*L*w/2*(N.T@N)
  for t in (.5-1/math.sqrt(12),.5+1/math.sqrt(12)):
   curvature=np.array([0,(-6+12*t)/L**2,(-4+6*t)/L,0,(6-12*t)/L**2,(-2+6*t)/L]);axial=np.array([-1/L,0,0,1/L,0,0])
   for f in range(16):y=m['height_m']*((f+.5)/16-.5);B.append((axial-y*curvature)@T);V.append(m['width_m']*m['height_m']*L/32);props.append(profiles[assign[m['id']]])
 for i,mass in enumerate(scene['dynamics']['added_mass_kg']):M[3*i,3*i]+=mass;M[3*i+1,3*i+1]+=mass
 props=np.array([[p[k] for k in ('youngs_modulus_pa','yield_stress_pa','hardening_modulus_pa')] for p in props]);active=np.ones(len(B),dtype=bool);active[32*cut:32*(cut+1)]=False;free=np.array([i for i in range(nd) if not nodes[i//3]['fixed'][i%3]]);load=np.zeros(nd)
 for v in scene['loads']:load[3*ids[v['node']]:3*ids[v['node']]+3]=[v[k] for k in ('fx_n','fy_n','mz_nm')]
 return np.array(B)[active],np.array(V)[active],props[active],M,free,load,active

def reference(scene,seed,ticks):
 B,V,props,M,free,load,mask=operators(scene);E,Y,H=props.T;dt=scene['dynamics']['dt_s'];alpha=scene['dynamics']['alpha_m_per_s'];F=load*seed['load_factor'];u=np.array(seed['displacement']);p=np.array([x['plastic_strain'] for m in seed['members'] for x in m['material_points']])[mask];q=np.array([x['accumulated_plastic_strain'] for m in seed['members'] for x in m['material_points']])[mask];vel=np.zeros(len(u));stress=E*(B@u-p);fint=B.T@(V*stress);acc=np.zeros(len(u));acc[free]=np.linalg.solve(M[np.ix_(free,free)],(F-fint)[free]);rows=[dict(u=u.copy(),v=vel.copy(),a=acc.copy(),stress=stress.copy(),q=q.copy())]
 for tick in range(ticks):
  pred=u+dt*vel+dt*dt*.25*acc;vp=vel+dt*.5*acc;x=pred.copy()
  for iteration in range(30):
   eps=B@x;trial=E*(eps-p);dp=np.maximum(np.abs(trial)-Y-H*q,0)/(E+H);sgn=np.sign(trial);stress=trial-E*sgn*dp;tangent=np.where(dp>0,E*H/(E+H),E);a=4/dt**2*(x-pred);v=vp+dt*.5*a;res=B.T@(V*stress)+M@(a+alpha*v)-F;K=B.T@((V*tangent)[:,None]*B)+M*(4/dt**2+2*alpha/dt);delta=np.linalg.solve(K[np.ix_(free,free)],-res[free]);x[free]+=delta
   if np.max(np.abs(delta))<1e-13:break
  assert iteration<29
  # Re-evaluate at the converged candidate before the single constitutive commit.
  trial=E*(B@x-p);dp=np.maximum(np.abs(trial)-Y-H*q,0)/(E+H);stress=trial-E*np.sign(trial)*dp;p+=np.sign(trial)*dp;q+=dp;u=x;acc=4/dt**2*(u-pred);vel=vp+dt*.5*acc;rows.append(dict(u=u.copy(),v=vel.copy(),a=acc.copy(),stress=stress.copy(),q=q.copy()))
 return rows
