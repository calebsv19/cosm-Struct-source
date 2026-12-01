"""Explicit conforming rectangular shell meshes and spatial assembly examples."""
import copy
from ss8_frame_models import cantilever

def base():
 m=cantilever();m.update(profile='shell_3d',nodes=[],members=[],panels=[],supports=[],loads=[],connections=[],sections=[]);return m

def orthotropic(m):
 mat=m['materials'][0];mat.update(kind=1,youngs_modulus_pa=0,shear_modulus_pa=0,poisson_ratio=0,ex_pa=12e9,ey_pa=3e9,gxy_pa=1.2e9,nu_xy=.2,gxz_pa=.8e9,gyz_pa=.4e9,allowable_y_tension_pa=3e6,allowable_y_compression_pa=4e6);return m

def patch(m,prefix,origin,xvec,yvec,nx,ny,t=.02,merge=True):
 """Model authoring helper only; exact shared IDs explicitly express continuity."""
 ids={};lookup={tuple(n['xyz_m']):n['id'] for n in m['nodes']}
 for j in range(ny+1):
  for i in range(nx+1):
   xyz=[round(origin[c]+xvec[c]*i/nx+yvec[c]*j/ny,14) for c in range(3)];key=tuple(xyz)
   if merge and key in lookup:id=lookup[key]
   else:id=f'{prefix}-n{i}-{j}';m['nodes'].append(dict(id=id,xyz_m=xyz));lookup[key]=id
   ids[i,j]=id
 for j in range(ny):
  for i in range(nx):m['panels'].append(dict(id=f'{prefix}-c{i}-{j}',nodes=[ids[i,j],ids[i+1,j],ids[i+1,j+1],ids[i,j+1]],material='mat',thickness_m=t,material_angle_rad=0,deflection_limit_m=.01))
 return ids

def plate(n=4,t=.02,ortho=False,support='simply',pressure=-1000):
 m=base();ids=patch(m,'plate',[0,0,0],[1,0,0],[0,1,0],n,n,t)
 for (i,j),id in ids.items():
  if support=='cantilever':mask=63 if i==0 else 0
  elif support=='clamped':mask=63 if i in [0,n] or j in [0,n] else 0
  else:mask=35|(4 if i in [0,n] or j in [0,n] else 0)|(8 if i in [0,n] else 0)|(16 if j in [0,n] else 0) # hard simply supported Navier boundary; uncoupled membrane/drill reduction
  if mask:m['supports'].append(dict(id='fix-'+id,node=id,dof_mask=mask))
 for p in m['panels']:m['loads'].append(dict(id='pressure-'+p['id'],target=p['id'],kind=2,local=1,values=[0,0,pressure,0,0,0]))
 if ortho:orthotropic(m)
 return m

def corner(n=2,elastic=False):
 m=base();wall=patch(m,'wall',[0,0,0],[1,0,0],[0,0,1],n,n);shelf=patch(m,'shelf',[0,0,1],[1,0,0],[0,1,0],n,n,merge=not elastic)
 for i in range(n+1):m['supports'].append(dict(id='base'+str(i),node=wall[i,0],dof_mask=63))
 if elastic:
  for i in range(n+1):m['connections'].append(dict(id='edgejoint'+str(i),node_a=wall[i,n],node_b=shelf[i,0],kind=1,dof_mask=63,axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=[0]*3,offset_b_m=[0]*3,stiffness=[1e8]*3+[1e6]*3))
 for p in m['panels']:
  if p['id'].startswith('shelf'):m['loads'].append(dict(id='load-'+p['id'],target=p['id'],kind=2,local=0,values=[0,0,-1000,0,0,0]))
 return m

def box(n=2):
 m=base();patch(m,'bottom',[0,0,0],[1,0,0],[0,1,0],n,n);patch(m,'back',[0,0,0],[1,0,0],[0,0,1],n,n);patch(m,'left',[0,0,0],[0,1,0],[0,0,1],n,n);patch(m,'right',[1,0,0],[0,1,0],[0,0,1],n,n);patch(m,'top',[0,0,1],[1,0,0],[0,1,0],n,n)
 for node in m['nodes']:
  if node['xyz_m'][2]==0:m['supports'].append(dict(id='fix-'+node['id'],node=node['id'],dof_mask=63))
 for p in m['panels']:
  if p['id'].startswith('top'):m['loads'].append(dict(id='load-'+p['id'],target=p['id'],kind=2,local=0,values=[0,0,-1000,0,0,0]))
 return m

def mixed(n=3,elastic=False):
 m=base();m['profile']='assembly_3d';m['sections']=cantilever()['sections'];ids=patch(m,'shelf',[0,0,0],[1,0,0],[0,1,0],n,n)
 # Two frame rails use explicit coincident nodes joined by physical translations,
 # avoiding a point torque transferred solely through artificial shell drilling.
 for side in [0,n]:
  for i in range(n+1):
   id=f'rail-{side}-{i}';m['nodes'].append(dict(id=id,xyz_m=[i/n,side/n,0]));m['connections'].append(dict(id='joint-'+id,node_a=id,node_b=ids[i,side],kind=int(elastic),dof_mask=7,axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=[0]*3,offset_b_m=[0]*3,stiffness=[1e7]*3+[0]*3 if elastic else [0]*6))
   if i==0:m['supports'].append(dict(id='fix-'+id,node=id,dof_mask=63))
   if i:m['members'].append(dict(id=f'beam-{side}-{i}',node_a=f'rail-{side}-{i-1}',node_b=id,material='mat',section='sec',local_y_hint=[0,1,0]))

 for p in m['panels']:m['loads'].append(dict(id='load-'+p['id'],target=p['id'],kind=2,local=1,values=[0,0,-1000,0,0,0]))
 return m

def distributor():
 m=plate(2,support='cantilever',pressure=0);m['nodes'].append(dict(id='reference',xyz_m=[1,.5,.2]))
 # Rigid line/reference transfer by translations at offsets; no point drill torque.
 for j in range(3):
  node=f'plate-n2-{j}';m['connections'].append(dict(id='dist'+str(j),node_a='reference',node_b=node,kind=0,dof_mask=7,axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=[0,j/2-.5,-.2],offset_b_m=[0]*3,stiffness=[0]*6))
 # Collinear edge samples do not determine rotation about its own axis.
 m['supports'].append(dict(id='reference-y-gauge',node='reference',dof_mask=16))
 m['loads'].append(dict(id='payload',target='reference',kind=0,local=0,values=[0,0,-100,10,0,30]));return m
