"""Optional external ShellMITC4 adapter; no native matrix/field reuse."""
import math
import numpy as np
import openseespymac as ops
from membrane_opensees_reference import mesh,volume

def solve(model):
 nodes,cells,regions,corners=mesh(model);ops.wipe();ops.model('basic','-ndm',3,'-ndf',6)
 for i,n in enumerate(nodes):ops.node(i+1,n['x'],n['y'],0)
 masks=[0]*len(nodes)
 for s in model['supports']:masks[corners[s['node']]]|=s['dof_mask']
 for s in model.get('region_supports',[]):
  assert not s.get('reference') and not s.get('edge_basis')
  for i in regions[s['region']]['ids']:masks[i]|=s['dof_mask']
 for i,mask in enumerate(masks):ops.fix(i+1,1,1,int(bool(mask&8)),int(bool(mask&16)),int(bool(mask&32)),1)
 mats={m['id']:m for m in model['materials']};sections={}
 for i,p in enumerate(sorted(model['panels'],key=lambda p:p['id'])):
  mat=mats[p['material']];assert 'orthotropic' not in mat;ops.section('ElasticMembranePlateSection',i+1,mat['youngs_modulus_pa'],mat['poisson_ratio'],p['thickness_m'],mat['density_kg_m3']);sections[p['id']]=i+1
 for i,c in enumerate(cells):ops.element('ShellMITC4',i+1,*[j+1 for j in c['nodes']],sections[c['panel']['id']])
 tag=len(cells)+1;mtag=1000
 for attachment in model.get('attachments',[]):
  ra,rb=regions[attachment['region_a']],regions[attachment['region_b']];na=ra['ids'];nb=rb['ids']
  if math.hypot(nodes[na[0]]['x']-nodes[nb[0]]['x'],nodes[na[0]]['y']-nodes[nb[0]]['y'])>1e-10:nb=list(reversed(nb))
  for k,(i,j) in enumerate(zip(na,nb)):
   dirs=[c+3 for c in range(3) if attachment['dof_mask']&(1<<(c+3))]
   if attachment['kind']=='rigid':ops.equalDOF(i+1,j+1,*dirs);continue
   tags=[]
   for c in range(3):
    if attachment['dof_mask']&(1<<(c+3)):
     coeff=attachment['stiffness'][c]*ra['weights'][k]/(1 if attachment.get('per_length') else ra['length']);ops.uniaxialMaterial('Elastic',mtag,coeff);tags.append(mtag);mtag+=1
   ops.element('zeroLength',tag,i+1,j+1,'-mat',*tags,'-dir',*dirs);tag+=1
 force=np.zeros((len(nodes),6));g=1/math.sqrt(3)
 for cell in cells:
  p=cell['panel'];mat=mats[p['material']];nx=p['divisions_x'];ny=p['divisions_y'];ci,cj=map(int,cell['id'].split(':')[-2:]);loads=[(mat['density_kg_m3']*p['thickness_m']*model['gravity_m_s2'][2],[0,0,1,1])]
  loads += [(l['pressure_pa'],l.get('patch',[0,0,1,1])) for l in model['loads'] if l['kind']=='pressure' and l['target']==p['id']]
  for q,patch in loads:
   left=max(patch[0],ci/nx);right=min(patch[2],(ci+1)/nx);bottom=max(patch[1],cj/ny);top=min(patch[3],(cj+1)/ny)
   if right<=left or top<=bottom:continue
   x0,x1=2*(left*nx-ci)-1,2*(right*nx-ci)-1;y0,y1=2*(bottom*ny-cj)-1,2*(top*ny-cj)-1
   for sx in [-g,g]:
    for sy in [-g,g]:
     x=(x0+x1)/2+sx*(x1-x0)/2;y=(y0+y1)/2+sy*(y1-y0)/2;shape=[(1-x)*(1-y)/4,(1+x)*(1-y)/4,(1+x)*(1+y)/4,(1-x)*(1+y)/4]
     jac=volume(nodes,cell,x,y,1)*(x1-x0)*(y1-y0)/4
     for i,n in enumerate(cell['nodes']):force[n,2]+=q*shape[i]*jac
 for l in model['loads']:
  if l['kind']=='nodal':force[corners[l['target']],2:5]+=l['components'][3:6]
  elif l['kind']=='edge_line':
   reg=regions[l['target']];assert not l.get('edge_basis')
   for n,w in zip(reg['ids'],reg['weights']):force[n,2:5]+=np.asarray(l['components'][3:6])*w
  else:assert l['kind']=='pressure'
 ops.timeSeries('Linear',1);ops.pattern('Plain',1,1)
 for i,f in enumerate(force):ops.load(i+1,*f)
 ops.constraints('Transformation');ops.numberer('RCM');ops.system('BandGeneral');ops.algorithm('Linear');ops.integrator('LoadControl',1);ops.analysis('Static');assert ops.analyze(1)==0
 u=np.asarray([ops.nodeDisp(i+1) for i in range(len(nodes))]);ops.reactions();r=np.asarray([ops.nodeReaction(i+1) for i in range(len(nodes))]);totals=[sum(r[:,2]),sum(n['y']*v[2]+v[3] for n,v in zip(nodes,r)),sum(-n['x']*v[2]+v[4] for n,v in zip(nodes,r))]
 fields=[np.asarray(ops.eleResponse(i+1,'stresses')).reshape(4,8)[[0,1,3,2]] for i in range(len(cells))]
 return dict(nodes=nodes,u=u[:,2:5],reactions=totals,energy=float(np.sum(force*u)/2),fields=fields)
