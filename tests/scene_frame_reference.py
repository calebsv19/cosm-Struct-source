"""Independent dense planar frame assembly; no app or core imports."""
import math

def solve(scene,force,position):
 import copy
 m=copy.deepcopy(scene['model']);members={v['id']:v for v in m['members']};nodes={v['id']:v for v in m['nodes']};path=[members[v] for v in scene['path']];length=[math.hypot(nodes[v['node_b']]['x_m']-nodes[v['node_a']]['x_m'],nodes[v['node_b']]['y_m']-nodes[v['node_a']]['y_m']) for v in path];distance=position*sum(length);i=0
 while i+1<len(path) and distance>length[i]:distance-=length[i];i+=1
 member=path[i];a,b=nodes[member['node_a']],nodes[member['node_b']];t=distance/length[i]
 tags={v['id']:i for i,v in enumerate(m['nodes'])};n=3*len(tags);K=[[0.]*n for _ in range(n)];F=[0.]*n;F[3*tags[member['node_a']]+1]=-force*(1-t);F[3*tags[member['node_b']]+1]=-force*t;mats={v['id']:v for v in m['materials']};sections={v['id']:v for v in m['sections']}
 assert not m['loads'] and m['gravity_m_s2']==[0,0,0] and not m['connections']
 for v in m['members']:
  assert not v['release_a'] and not v['release_b'];ia,ib=tags[v['node_a']],tags[v['node_b']];a,b=m['nodes'][ia],m['nodes'][ib];dx,dy=b['x_m']-a['x_m'],b['y_m']-a['y_m'];L=math.hypot(dx,dy);c,s=dx/L,dy/L;E=mats[v['material']]['youngs_modulus_pa'];sec=sections[v['section']];EA=E*sec['width_m']*sec['height_m'];EI=E*sec['width_m']*sec['height_m']**3/12
  k=[[0.]*6 for _ in range(6)]
  for a,b,value in [(0,0,EA/L),(0,3,-EA/L),(3,0,-EA/L),(3,3,EA/L)]:k[a][b]=value
  ids=[1,2,4,5];bend=[[12,6*L,-12,6*L],[6*L,4*L*L,-6*L,2*L*L],[-12,-6*L,12,-6*L],[6*L,2*L*L,-6*L,4*L*L]]
  for a in range(4):
   for b in range(4):k[ids[a]][ids[b]]=EI/L**3*bend[a][b]
  T=[[0.]*6 for _ in range(6)]
  for j in [0,3]:T[j][j]=c;T[j][j+1]=s;T[j+1][j]=-s;T[j+1][j+1]=c;T[j+2][j+2]=1
  indexes=[3*ia+j for j in range(3)]+[3*ib+j for j in range(3)]
  for a in range(6):
   for b in range(6):K[indexes[a]][indexes[b]]+=sum(T[u][a]*k[u][v]*T[v][b] for u in range(6) for v in range(6))
 fixed=set()
 for support in m['supports']:
  for j in range(3):
   if support['dof_mask']&(1<<j):fixed.add(3*tags[support['node']]+j)
 free=[i for i in range(n) if i not in fixed];A=[[K[i][j] for j in free]+[F[i]] for i in free]
 for j in range(len(free)):
  p=max(range(j,len(free)),key=lambda i:abs(A[i][j]));A[p],A[j]=A[j],A[p];pivot=A[j][j];assert abs(pivot)>1e-9
  for i in range(j+1,len(free)):
   factor=A[i][j]/pivot
   for k in range(j+1,len(free)+1):A[i][k]-=factor*A[j][k]
 u=[0.]*n
 for j in range(len(free)-1,-1,-1):u[free[j]]=(A[j][-1]-sum(A[j][k]*u[free[k]] for k in range(j+1,len(free))))/A[j][j]
 reactions={v['id']:[sum(K[3*tags[v['node']]+j][k]*u[k] for k in range(n))-F[3*tags[v['node']]+j] for j in range(3)] for v in m['supports']};return {v['id']:u[3*i:3*i+3] for i,v in enumerate(m['nodes'])},reactions,.5*sum(a*b for a,b in zip(F,u))
