"""Independent NumPy frame assembly and exact modal linear-force response.

No solver/app imports. Consistent translational bending mass and Hermite stiffness
come from the standard two-node Euler-Bernoulli energy integrals. Each path-node
crossing splits the exact forcing intervals, independently of the C fixed grid.
"""
import math
import numpy as np
def eigh(k,m):
 lower=np.linalg.cholesky(m);inverse=np.linalg.inv(lower);values,vectors=np.linalg.eigh(inverse@k@inverse.T);return values,np.linalg.solve(lower.T,vectors)

def assemble(scene):
 m=scene['model'];nodes=m['nodes'];tags={n['id']:i for i,n in enumerate(nodes)};n=3*len(nodes);K=np.zeros((n,n));M=K.copy();materials={v['id']:v for v in m['materials']};sections={v['id']:v for v in m['sections']}
 for member in m['members']:
  ia,ib=tags[member['node_a']],tags[member['node_b']];dx=nodes[ib]['x_m']-nodes[ia]['x_m'];dy=nodes[ib]['y_m']-nodes[ia]['y_m'];L=math.hypot(dx,dy);c,s=dx/L,dy/L;mat=materials[member['material']];sec=sections[member['section']];A=sec['width_m']*sec['height_m'];I=A*sec['height_m']**2/12;E=mat['youngs_modulus_pa'];mass=mat['density_kg_m3']*A*L
  k=np.zeros((6,6));mass_matrix=k.copy();ix=[0,3];k[np.ix_(ix,ix)]=E*A/L*np.array([[1,-1],[-1,1]]);mass_matrix[np.ix_(ix,ix)]=mass/6*np.array([[2,1],[1,2]]);ix=[1,2,4,5]
  k[np.ix_(ix,ix)]=E*I/L**3*np.array([[12,6*L,-12,6*L],[6*L,4*L*L,-6*L,2*L*L],[-12,-6*L,12,-6*L],[6*L,2*L*L,-6*L,4*L*L]])
  mass_matrix[np.ix_(ix,ix)]=mass/420*np.array([[156,22*L,54,-13*L],[22*L,4*L*L,13*L,-3*L*L],[54,13*L,156,-22*L],[-13*L,-3*L*L,-22*L,4*L*L]])
  T=np.zeros((6,6))
  for j in [0,3]:T[j:j+3,j:j+3]=[[c,s,0],[-s,c,0],[0,0,1]]
  ids=[3*ia+i for i in range(3)]+[3*ib+i for i in range(3)];K[np.ix_(ids,ids)]+=T.T@k@T;M[np.ix_(ids,ids)]+=T.T@mass_matrix@T
 fixed={3*tags[v['node']]+j for v in m['supports'] for j in range(3) if v['dof_mask']&(1<<j)};free=[i for i in range(n) if i not in fixed]
 return K,M,free,tags

def force(scene,time,tags):
 F=np.zeros(3*len(tags));cross=scene['dynamics']['crossing_s'];P=scene['controls']['force_n']
 if time>cross:return F
 nodes={v['id']:v for v in scene['model']['nodes']};members={v['id']:v for v in scene['model']['members']};path=[members[v] for v in scene['path']];lengths=[math.hypot(nodes[v['node_b']]['x_m']-nodes[v['node_a']]['x_m'],nodes[v['node_b']]['y_m']-nodes[v['node_a']]['y_m']) for v in path];distance=max(0,min(1,time/cross))*sum(lengths);i=0
 while i+1<len(path) and distance>lengths[i]:distance-=lengths[i];i+=1
 t=distance/lengths[i];F[3*tags[path[i]['node_a']]+1]-=P*(1-t);F[3*tags[path[i]['node_b']]+1]-=P*t
 return F

def modal_reference(scene,times):
 K,M,free,tags=assemble(scene);kr=K[np.ix_(free,free)];mr=M[np.ix_(free,free)];eigen,phi=eigh(kr,mr);omega=np.sqrt(eigen);alpha=scene['dynamics']['alpha_m_per_s'];beta=scene['dynamics']['beta_k_s'];c=alpha+beta*eigen;a=c/2;wd=np.sqrt(eigen-a*a);assert np.all(np.isfinite(wd))
 nodes={v['id']:v for v in scene['model']['nodes']};members={v['id']:v for v in scene['model']['members']};lengths=[math.hypot(nodes[members[v]['node_b']]['x_m']-nodes[members[v]['node_a']]['x_m'],nodes[members[v]['node_b']]['y_m']-nodes[members[v]['node_a']]['y_m']) for v in scene['path']];cross=scene['dynamics']['crossing_s'];boundaries=[cross*v/sum(lengths) for v in np.cumsum(lengths)];events=sorted(set([0,*map(float,times),*boundaries]));q=np.zeros(len(free));v=q.copy();previous=0;results={}
 for t in events:
  h=t-previous
  if h:
   # At exit, both previous and next projected force are zero for the supported path endpoint.
   f0=phi.T@force(scene,previous,tags)[free];f1=phi.T@force(scene,t,tags)[free];slope=(f1-f0)/h;y=q-f0/eigen+c*slope/eigen**2;vy=v-slope/eigen;b=(vy+a*y)/wd;co=np.cos(wd*h);si=np.sin(wd*h);dec=np.exp(-a*h);q=dec*(y*co+b*si)+f1/eigen-c*slope/eigen**2;v=dec*(-a*(y*co+b*si)+wd*(-y*si+b*co))+slope/eigen
  full=np.zeros(K.shape[0]);full[free]=phi@q;results[t]=full;previous=t
 return results,omega/(2*np.pi)

def newmark_reference(scene,times):
 K,M,free,tags=assemble(scene);kr=K[np.ix_(free,free)];mr=M[np.ix_(free,free)];d=scene['dynamics'];C=d['alpha_m_per_s']*mr+d['beta_k_s']*kr;dt=d['dt_s'];factor=np.linalg.inv(mr+.5*dt*C+.25*dt*dt*kr);u=np.zeros(len(free));v=u.copy();a=np.linalg.solve(mr,force(scene,0,tags)[free]);out={};ticks={round(t/dt):t for t in times}
 for tick in range(max(ticks)+1):
  if tick:
   up=u+dt*v+.25*dt*dt*a;vp=v+.5*dt*a;an=factor@(force(scene,tick*dt,tags)[free]-kr@up-C@vp);u=up+.25*dt*dt*an;v=vp+.5*dt*an;a=an
  if tick in ticks:
   full=np.zeros(K.shape[0]);full[free]=u;out[ticks[tick]]=full
 return out
