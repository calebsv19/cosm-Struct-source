"""Validation-only OpenSees shell assembly and analytical Mindlin/Navier series."""
import math
import numpy as np

def navier(m,x=.5,y=.5,terms=41):
 mat=m['materials'][0];t=m['panels'][0]['thickness_m'];q=m['loads'][0]['values'][2]
 if mat.get('kind',0)==0:E1=E2=mat['youngs_modulus_pa'];nu=mat['poisson_ratio'];G=mat['shear_modulus_pa'];Gx=Gy=G
 else:E1=mat['ex_pa'];E2=mat['ey_pa'];nu=mat['nu_xy'];G=mat['gxy_pa'];Gx=mat['gxz_pa'];Gy=mat['gyz_pa']
 den=1-nu*nu*E2/E1;D1=E1/den*t**3/12;D2=E2/den*t**3/12;D12=nu*E2/den*t**3/12;D66=G*t**3/12;Sx=5/6*Gx*t;Sy=5/6*Gy*t;w=0
 for i in range(1,terms,2):
  for j in range(1,terms,2):
   a=i*math.pi;b=j*math.pi;K=np.array([[Sx*a*a+Sy*b*b,-Sx*a,-Sy*b],[-Sx*a,D1*a*a+D66*b*b+Sx,(D12+D66)*a*b],[-Sy*b,(D12+D66)*a*b,D2*b*b+D66*a*a+Sy]])
   coefficient=np.linalg.solve(K,[16*q/(math.pi**2*i*j),0,0])[0];w+=coefficient*math.sin(a*x)*math.sin(b*y)
 return w

def opensees(m):
 import openseespy.opensees as ops
 ops.wipe();ops.model('basic','-ndm',3,'-ndf',6);nodes={n['id']:np.array(n['xyz_m'],float) for n in m['nodes']};tags={id:i+1 for i,id in enumerate(nodes)};materials={x['id']:x for x in m['materials']};sections={x['id']:x for x in m['sections']};loads={id:np.zeros(6) for id in nodes}
 for id,xyz in nodes.items():ops.node(tags[id],*xyz)
 for s in m['supports']:ops.fix(tags[s['node']],*[int(bool(s['dof_mask']&(1<<i))) for i in range(6)])
 for i,e in enumerate(m['members'],1):
  mat=materials[e['material']];sec=sections[e['section']];x=nodes[e['node_b']]-nodes[e['node_a']];x/=np.linalg.norm(x);y=np.array(e['local_y_hint'],float);y-=x*np.dot(x,y);y/=np.linalg.norm(y);ops.geomTransf('Linear',i,*np.cross(x,y));ops.element('elasticBeamColumn',i,tags[e['node_a']],tags[e['node_b']],sec['area_m2'],mat['youngs_modulus_pa'],mat['shear_modulus_pa'],sec['torsion_j_m4'],sec['iy_m4'],sec['iz_m4'],i)
 for i,p in enumerate(m['panels'],1):
  mat=materials[p['material']];assert mat.get('kind',0)==0
  ops.section('ElasticMembranePlateSection',i,mat['youngs_modulus_pa'],mat['poisson_ratio'],p['thickness_m'],mat['density_kg_m3']);ops.element('ShellMITC4',1000+i,*[tags[id] for id in p['nodes']],i)
  xyz=[nodes[id] for id in p['nodes']];x=xyz[1]-xyz[0];y=xyz[3]-xyz[0];width=np.linalg.norm(x);height=np.linalg.norm(y);x/=width;y/=height;R=np.array([x,y,np.cross(x,y)]);area=width*height;q=np.array(m['gravity_m_s2'])*mat['density_kg_m3']*p['thickness_m']
  for l in m['loads']:
   if l['target']==p['id'] and l['kind']==2:q+=R.T@np.array(l['values'][:3]) if l['local'] else np.array(l['values'][:3])
   if l['target']==p['id'] and l['kind']==3:
    force=R.T@np.array(l['values'][:3]) if l['local'] else np.array(l['values'][:3]);length=height if l['edge']%2 else width
    for end in [l['edge'],(l['edge']+1)%4]:loads[p['nodes'][end]][:3]+=force*length/2
  for id in p['nodes']:loads[id][:3]+=q*area/4
 for l in m['loads']:
  if l['kind']==0:loads[l['target']]+=np.array(l['values'])
 for i,j in enumerate(m.get('connections',[]),1):
  assert not any(j['offset_a_m']+j['offset_b_m']) and j['axis_x']==[1,0,0] and j['local_y_hint']==[0,1,0]
  if not j['kind']:ops.equalDOF(tags[j['node_a']],tags[j['node_b']],*[c+1 for c in range(6) if j['dof_mask']&(1<<c)])
  else:
   mats=[];dirs=[]
   for c in range(6):
    if j['dof_mask']&(1<<c):tag=10000+6*i+c;ops.uniaxialMaterial('Elastic',tag,j['stiffness'][c]);mats.append(tag);dirs.append(c+1)
   ops.element('zeroLength',10000+i,tags[j['node_a']],tags[j['node_b']],'-mat',*mats,'-dir',*dirs)
 ops.timeSeries('Linear',1);ops.pattern('Plain',1,1)
 for id,f in loads.items():ops.load(tags[id],*f)
 # Lagrange enforces exact constraints without adding compliance/penalty.
 if any(not j['kind'] for j in m.get('connections',[])):ops.constraints('Lagrange');ops.system('FullGeneral')
 else:ops.constraints('Plain');ops.system('BandSPD')
 ops.numberer('Plain');ops.algorithm('Linear');ops.integrator('LoadControl',1);ops.analysis('Static');status=ops.analyze(1)
 if status!=0:raise AssertionError('OpenSees solve failed '+str(status))
 ops.reactions();fields={p['id']:ops.eleResponse(1000+i,'stresses') for i,p in enumerate(m['panels'],1)}
 return {id:dict(displacement=ops.nodeDisp(tag),reaction=ops.nodeReaction(tag)) for id,tag in tags.items()},fields

def navier_fields(m,xy,terms=41):
 mat=m['materials'][0];t=m['panels'][0]['thickness_m'];q=m['loads'][0]['values'][2]
 if mat.get('kind',0)==0:E1=E2=mat['youngs_modulus_pa'];nu=mat['poisson_ratio'];G=mat['shear_modulus_pa'];Gx=Gy=G
 else:E1=mat['ex_pa'];E2=mat['ey_pa'];nu=mat['nu_xy'];G=mat['gxy_pa'];Gx=mat['gxz_pa'];Gy=mat['gyz_pa']
 den=1-nu*nu*E2/E1;D=np.array([[E1,nu*E2,0],[nu*E2,E2,0],[0,0,G*den]])/den*t**3/12;Sx=5/6*Gx*t;Sy=5/6*Gy*t;points=np.array(xy);w=np.zeros(len(points));moment=np.zeros((len(points),3));shear=np.zeros((len(points),2))
 for i in range(1,terms,2):
  for j in range(1,terms,2):
   a=i*math.pi;b=j*math.pi;K=np.array([[Sx*a*a+Sy*b*b,-Sx*a,-Sy*b],[-Sx*a,D[0,0]*a*a+D[2,2]*b*b+Sx,(D[0,1]+D[2,2])*a*b],[-Sy*b,(D[0,1]+D[2,2])*a*b,D[1,1]*b*b+D[2,2]*a*a+Sy]]);W,X,Y=np.linalg.solve(K,[16*q/(math.pi**2*i*j),0,0]);sx=np.sin(a*points[:,0]);sy=np.sin(b*points[:,1]);cx=np.cos(a*points[:,0]);cy=np.cos(b*points[:,1]);w+=W*sx*sy;curv=np.column_stack([-a*X*sx*sy,-b*Y*sx*sy,(b*X+a*Y)*cx*cy]);moment+=curv@D.T;shear[:,0]+=Sx*(a*W-X)*cx*sy;shear[:,1]+=Sy*(b*W-Y)*sx*cy
 return w,moment,shear
