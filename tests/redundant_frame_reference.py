"""Independent convex incremental-energy minimizer; no native tangent/Newton reuse."""
import math
import numpy as np

def reference_failure(scene,factors):
 nodes=scene['nodes'];ids={n['id']:i for i,n in enumerate(nodes)};nd=3*len(nodes);rows=[];volume=[];props=[]
 profiles={p['id']:p['properties'] for p in scene['material_profiles']};assign={a['target']:a['profile'] for a in scene['material_assignments']}
 for m in scene['members']:
  a,b=[ids[m[k]] for k in ('node_a','node_b')];dx=nodes[b]['x_m']-nodes[a]['x_m'];dy=nodes[b]['y_m']-nodes[a]['y_m'];L=math.hypot(dx,dy);c,s=dx/L,dy/L
  T=np.zeros((6,nd))
  for end,n in enumerate((a,b)):T[3*end,3*n:3*n+2]=[c,s];T[3*end+1,3*n:3*n+2]=[-s,c];T[3*end+2,3*n+2]=1
  for t in (.5-1/math.sqrt(12),.5+1/math.sqrt(12)):
   curvature=np.array([0,(-6+12*t)/L**2,(-4+6*t)/L,0,(6-12*t)/L**2,(-2+6*t)/L]);axial=np.array([-1/L,0,0,1/L,0,0])
   for f in range(16):
    y=m['height_m']*((f+.5)/16-.5);rows.append((axial-y*curvature)@T);volume.append(m['width_m']*m['height_m']*L/32);props.append(profiles[assign[m['id']]])
 B=np.array(rows);V=np.array(volume);E=np.array([p['youngs_modulus_pa'] for p in props]);Y=np.array([p['yield_stress_pa'] for p in props]);H=np.array([p['hardening_modulus_pa'] for p in props]);free=np.array([i for i in range(nd) if not nodes[i//3]['fixed'][i%3]])
 K=B.T@((V*E)[:,None]*B);W=np.linalg.inv(np.linalg.cholesky(K[np.ix_(free,free)]).T);C=B[:,free]@W;load=np.zeros(nd)
 for v in scene['loads']:load[3*ids[v['node']]:3*ids[v['node']]+3]=[v[k] for k in ('fx_n','fy_n','mz_nm')]
 p=np.zeros(len(V));q=p.copy();z=np.zeros(len(free));diss=0;frames=[]
 failed=False;cut=next(i for i,m in enumerate(scene['members']) if m['id']==scene['failure']['member']);event_factor=scene['failure']['load_factor'];events=[]
 steps=[]
 for factor in factors:
  if not failed and factor>=event_factor:
   steps.extend([(event_factor,'before'),(event_factor,'remove')]);failed=True
  steps.append((factor,'output'))
 failed=False
 for factor,stage in steps:
  if stage=='remove':
   V[32*cut:32*(cut+1)]=0;failed=True
   K=B.T@((V*E)[:,None]*B);W=np.linalg.inv(np.linalg.cholesky(K[np.ix_(free,free)]).T);C=B[:,free]@W;z=np.linalg.solve(W,u[free])
  F=load*factor;fz=W.T@F[free]
  def evaluate(z):
   eps=C@z;trial=E*(eps-p);over=np.maximum(np.abs(trial)-Y-H*q,0);dp=over/(E+H);stress=trial-E*np.sign(trial)*dp
   phi=np.sum(V*(.5*E*(eps-p)**2-.5*over**2/(E+H)))-fz@z;g=C.T@(V*stress)-fz
   return phi,g,eps,stress,dp,np.sign(trial)
  inv=np.eye(len(z));value=evaluate(z)
  for iteration in range(2000):
   phi,g,*_=value
   if np.max(np.abs(g))<2e-8:break
   direction=-inv@g
   if g@direction>=0:direction=-g;inv=np.eye(len(z))
   alpha=1
   for _ in range(55):
    candidate=evaluate(z+alpha*direction)
    if candidate[0]<=phi+1e-4*alpha*(g@direction)+1e-12:break
    alpha*=.5
   step=alpha*direction;newz=z+step;delta=candidate[1]-g;curvature=step@delta
   if curvature>1e-20:
    R=np.eye(len(z))-np.outer(step,delta)/curvature;inv=R@inv@R.T+np.outer(step,step)/curvature
   z=newz;value=candidate
  phi,g,eps,stress,dp,sign=value
  assert np.max(np.abs(g))<2e-6,(factor,iteration,np.max(np.abs(g)))
  dp=np.where(V>0,dp,0);p=p+sign*dp;q=q+dp;diss+=np.sum(V*Y*dp);u=np.zeros(nd);u[free]=W@z
  frame=dict(u=u,reaction=B.T@(V*stress)-F,stress=stress.copy(),p=p.copy(),q=q.copy(),elastic=np.sum(.5*V*stress**2/E),hardening=np.sum(.5*V*H*q*q),dissipation=diss,gradient=float(np.max(np.abs(g))))
  if stage=='output':frames.append(frame)
  else:events.append(frame)
 return frames
