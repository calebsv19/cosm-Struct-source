"""Independent convex incremental-energy minimizer; no native tangent/Newton reuse."""
import math
import numpy as np

def reference(scene,factors,case,released_end=None,initial=None,assembled=False):
 nodes=scene['nodes'];ids={n['id']:i for i,n in enumerate(nodes)};physical=3*len(nodes);nd=physical+(2 if case else 0);rows=[];volume=[];props=[];joint=scene['joint_comparison'];roof=next(i for i,m in enumerate(scene['members']) if m['id']==joint['member']);Ks=np.zeros((nd,nd));joint_rows=[]
 profiles={p['id']:p['properties'] for p in scene['material_profiles']};assign={a['target']:a['profile'] for a in scene['material_assignments']}
 for member_index,m in enumerate(scene['members']):
  a,b=[ids[m[k]] for k in ('node_a','node_b')];dx=nodes[b]['x_m']-nodes[a]['x_m'];dy=nodes[b]['y_m']-nodes[a]['y_m'];L=math.hypot(dx,dy);c,s=dx/L,dy/L
  T=np.zeros((6,nd))
  for end,n in enumerate((a,b)):T[3*end,3*n:3*n+2]=[c,s];T[3*end+1,3*n:3*n+2]=[-s,c];T[3*end+2,3*n+2]=1
  if case and member_index==roof:
   k=joint['moderate_nm_per_rad' if case==1 else 'flexible_nm_per_rad']
   for end,n in enumerate((a,b)):
    T[3*end+2,3*n+2]=0;T[3*end+2,physical+end]=1;v=np.zeros(nd);v[physical+end]=1;v[3*n+2]=-1;joint_rows.append(v)
  for t in (.5-1/math.sqrt(12),.5+1/math.sqrt(12)):
   curvature=np.array([0,(-6+12*t)/L**2,(-4+6*t)/L,0,(6-12*t)/L**2,(-2+6*t)/L]);axial=np.array([-1/L,0,0,1/L,0,0])
   for f in range(16):
    y=m['height_m']*((f+.5)/16-.5);rows.append((axial-y*curvature)@T);volume.append(m['width_m']*m['height_m']*L/32);props.append(profiles[assign[m['id']]])
 beam_points=len(rows)
 if case:
  law=joint.get('yielding');label='moderate' if case==1 else 'flexible';k=joint[label+'_nm_per_rad']
  for row in joint_rows:rows.append(row);volume.append(1);props.append(dict(youngs_modulus_pa=k,yield_stress_pa=law[label+'_yield_moment_nm'] if law else 1e100,hardening_modulus_pa=law[label+'_hardening_nm_per_rad'] if law else 0))
 if released_end is not None:rows[beam_points+released_end]=np.zeros(nd)
 B=np.array(rows);V=np.array(volume);E=np.array([p['youngs_modulus_pa'] for p in props]);Y=np.array([p['yield_stress_pa'] for p in props]);H=np.array([p['hardening_modulus_pa'] for p in props]);free=np.array([i for i in range(nd) if i>=physical or not nodes[i//3]['fixed'][i%3]])
 K=B.T@((V*E)[:,None]*B)+Ks;W=np.linalg.inv(np.linalg.cholesky(K[np.ix_(free,free)]).T);C=B[:,free]@W;load=np.zeros(nd)
 for v in scene['loads']:load[3*ids[v['node']]:3*ids[v['node']]+3]=[v[k] for k in ('fx_n','fy_n','mz_nm')]
 S=W.T@Ks[np.ix_(free,free)]@W
 if assembled:return B,V,E,Y,H,free,load
 p=np.zeros(len(V)) if initial is None else initial["full_p"].copy();q=np.zeros(len(V)) if initial is None else initial["full_q"].copy();z=np.zeros(len(free)) if initial is None else np.linalg.solve(W,initial["u"][free]);diss=np.sum(V*Y*q);frames=[]
 for factor in factors:
  F=load*factor;fz=W.T@F[free]
  def evaluate(z):
   eps=C@z;trial=E*(eps-p);over=np.maximum(np.abs(trial)-Y-H*q,0);dp=over/(E+H);stress=trial-E*np.sign(trial)*dp
   energy=V*(.5*E*(eps-p)**2-.5*over**2/(E+H))
   if released_end is not None:stress[beam_points+released_end]=0;dp[beam_points+released_end]=0;energy[beam_points+released_end]=0
   phi=np.sum(energy)+.5*z@S@z-fz@z;g=C.T@(V*stress)+S@z-fz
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
  p=p+sign*dp;q=q+dp;diss+=np.sum(V*Y*dp);u=np.zeros(nd);u[free]=W@z
  frames.append(dict(full_p=p.copy(),full_q=q.copy(),u=u,reaction=B.T@(V*stress)+Ks@u-F,stress=stress[:beam_points].copy(),p=p[:beam_points].copy(),q=q[:beam_points].copy(),joint_energy=np.sum(.5*V[beam_points:]*stress[beam_points:]**2/E[beam_points:]),joint_p=p[beam_points:].copy(),joint_q=q[beam_points:].copy(),joint_moment=stress[beam_points:].copy(),joint_hardening=np.sum(.5*H[beam_points:]*q[beam_points:]**2),joint_dissipation=np.sum(Y[beam_points:]*q[beam_points:]),elastic=np.sum(.5*V*stress**2/E)+.5*u@Ks@u,hardening=np.sum(.5*V*H*q*q),dissipation=diss,gradient=float(np.max(np.abs(g)))))
 return frames
