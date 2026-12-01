"""Independent OpenSees Q4 adapter: authored mesh/load meaning, not native matrices."""
import math
import numpy as np
import openseespymac as ops

def mesh(model):
 authored={n['id']:n for n in model['nodes']};nodes=[];cells=[];grids={}
 for p in sorted(model['panels'],key=lambda p:p['id']):
  nx=p.get('divisions_x',1) or 1;ny=p.get('divisions_y',1) or 1;corners=[authored[id] for id in p['nodes']];offset=len(nodes);grid={}
  for j in range(ny+1):
   for i in range(nx+1):
    x,y=i/nx,j/ny;weights=[(1-x)*(1-y),x*(1-y),x*y,(1-x)*y];id=f"{p['id']}:n:{i}:{j}";grid[i,j]=len(nodes);nodes.append(dict(id=id,x=sum(w*n['x_m'] for w,n in zip(weights,corners)),y=sum(w*n['y_m'] for w,n in zip(weights,corners))))
  for j in range(ny):
   for i in range(nx):cells.append(dict(id=f"{p['id']}:q:{i}:{j}",panel=p,nodes=[grid[i,j],grid[i+1,j],grid[i+1,j+1],grid[i,j+1]]))
  grids[p['id']]=grid
 regions={}
 for r in model.get('regions',[]):
  p=next(p for p in model['panels'] if p['id']==r['panel']);nx=p.get('divisions_x',1) or 1;ny=p.get('divisions_y',1) or 1;n=ny if r['edge']%2 else nx;ids=[]
  for k in range(round(r['start']*n),round(r['end']*n)+1):
   ij=[(k,0),(nx,k),(nx-k,ny),(0,ny-k)][r['edge']];ids.append(grids[p['id']][ij])
  weights=np.zeros(len(ids))
  for k in range(1,len(ids)):
   a,b=nodes[ids[k-1]],nodes[ids[k]];ds=math.hypot(b['x']-a['x'],b['y']-a['y']);weights[k-1:k+1]+=ds/2
  a,b=nodes[ids[0]],nodes[ids[-1]];length=sum(weights);regions[r['id']]=dict(ids=ids,weights=weights,length=length,tx=(b['x']-a['x'])/length,ty=(b['y']-a['y'])/length,panel=p)
 corners={}
 for p in model['panels']:
  nx=p.get('divisions_x',1) or 1;ny=p.get('divisions_y',1) or 1
  for id,ij in zip(p['nodes'],[(0,0),(nx,0),(nx,ny),(0,ny)]):corners[id]=grids[p['id']][ij]
 return nodes,cells,regions,corners

def volume(nodes,cell,xi,eta,thickness):
 dx=[-(1-eta)/4,(1-eta)/4,(1+eta)/4,-(1+eta)/4];dy=[-(1-xi)/4,-(1+xi)/4,(1+xi)/4,(1-xi)/4];xy=np.array([[nodes[i]['x'],nodes[i]['y']] for i in cell['nodes']]);return float(np.linalg.det(np.array([dx,dy])@xy))*thickness

def solve(model):
 nodes,cells,regions,corners=mesh(model);ops.wipe();ops.model('basic','-ndm',2,'-ndf',2)
 for i,n in enumerate(nodes):ops.node(i+1,n['x'],n['y'])
 masks=[0]*len(nodes)
 for s in model['supports']:masks[corners[s['node']]]|=s['dof_mask']
 for s in model.get('region_supports',[]):
  assert not s.get('reference',False) and not s.get('edge_basis',False)
  for i in regions[s['region']]['ids']:masks[i]|=s['dof_mask']
 for i,mask in enumerate(masks):
  if mask:ops.fix(i+1,int(bool(mask&1)),int(bool(mask&2)))
 mats={m['id']:m for m in model['materials']};mtags={id:i+1 for i,id in enumerate(sorted(mats))}
 for id,tag in mtags.items():m=mats[id];assert 'orthotropic' not in m;ops.nDMaterial('ElasticIsotropic',tag,m['youngs_modulus_pa'],m['poisson_ratio'])
 for i,c in enumerate(cells):
  p=c['panel'];m=mats[p['material']];gx,gy=model['gravity_m_s2'][:2];ops.element('quad',i+1,*[j+1 for j in c['nodes']],p['thickness_m'],'PlaneStress',mtags[p['material']],0,0,m['density_kg_m3']*gx,m['density_kg_m3']*gy)
 springs=[];tag=len(cells)+1;mtag=1000
 for a in model.get('attachments',[]):
  ra,rb=regions[a['region_a']],regions[a['region_b']];na=ra['ids'];nb=rb['ids']
  if math.hypot(nodes[na[0]]['x']-nodes[nb[0]]['x'],nodes[na[0]]['y']-nodes[nb[0]]['y'])>1e-10:nb=list(reversed(nb))
  for k,(i,j) in enumerate(zip(na,nb)):
   if a['kind']=='rigid':ops.equalDOF(i+1,j+1,*[c+1 for c in range(2) if a['dof_mask']&(1<<c)]);continue
   coeff=[a['stiffness'][c]*ra['weights'][k]/(1 if a.get('per_length') else ra['length']) for c in range(2)];directions=[];mat=[]
   for c in range(2):
    if a['dof_mask']&(1<<c):ops.uniaxialMaterial('Elastic',mtag,coeff[c]);mat.append(mtag);directions.append(c+1);mtag+=1
   ops.element('zeroLength',tag,i+1,j+1,'-mat',*mat,'-dir',*directions);springs.append((tag,i,j,coeff));tag+=1
 force=np.zeros((len(nodes),2));ops.timeSeries('Linear',1);ops.pattern('Plain',1,1)
 for load in model['loads']:
  if load['kind']=='nodal':force[corners[load['target']]]+=load['components'][:2];continue
  r=regions[load['target']];x,y=load['components'][:2]
  if load.get('edge_basis'):x,y=r['ty']*x+r['tx']*y,-r['tx']*x+r['ty']*y
  factor=r['panel']['thickness_m'] if load['kind']=='edge_traction' else 1
  for id,w in zip(r['ids'],r['weights']):force[id]+=np.array([x,y])*factor*w
 for i,f in enumerate(force):ops.load(i+1,*f)
 ops.constraints('Transformation');ops.numberer('RCM');ops.system('BandGeneral');ops.algorithm('Linear');ops.integrator('LoadControl',1);ops.analysis('Static');assert ops.analyze(1)==0
 u=np.array([ops.nodeDisp(i+1) for i in range(len(nodes))]);ops.reactions();reactions=np.array([ops.nodeReaction(i+1) for i in range(len(nodes))]);fields=[];energy=0;g=1/math.sqrt(3)
 for i,c in enumerate(cells):
  stress=np.array(ops.eleResponse(i+1,'stresses')).reshape(4,3)[[0,1,3,2]];strain=np.array(ops.eleResponse(i+1,'strains')).reshape(4,3)[[0,1,3,2]];fields.append((stress,strain))
  for k in range(4):energy+=.5*float(stress[k]@strain[k])*volume(nodes,c,g if k&1 else -g,g if k&2 else -g,c['panel']['thickness_m'])
 attachment_force=np.zeros(2);spring_energy=0
 for tag,i,j,k in springs:delta=u[j]-u[i];f=np.array(k)*delta;attachment_force+=f;spring_energy+=.5*float(delta@f)
 totals=[float(sum(reactions[:,0])),float(sum(reactions[:,1])),float(sum(n['x']*r[1]-n['y']*r[0] for n,r in zip(nodes,reactions)))];return dict(nodes=nodes,cells=cells,u=u,fields=fields,reactions=totals,energy=energy+spring_energy,attachment_force=attachment_force,spring_energy=spring_energy)
