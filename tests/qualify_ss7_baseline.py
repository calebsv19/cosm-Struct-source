"""Optional NumPy/LAPACK and closed-form modal comparisons, never a runtime dependency."""
import argparse,copy,hashlib,json,math,subprocess,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from plate_qualification_models import plate,orthotropic
from ss6_qualification_models import chain
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);checks=0;rows=[]

def check(v,msg):
 global checks
 checks+=1;assert v,msg

def run(model,name):
 path=a.output/(name+'.json');path.write_text(json.dumps(model));t=time.monotonic()
 with NativeSession(a.binary,a.output) as session:r=session.call('dynamic_baseline',dict(path=path.name,mode_count=3))
 elapsed=time.monotonic()-t;check(r['initial_relative_residual']<=1e-10,'Initial acceptance');check(r['modal_mass_orthogonality_error']<=1e-8,'Mass orthogonality');check(all(v['relative_residual']<=1e-10 for v in r['modes']),'Modal residuals')
 if r['matrices_included']:
  n=r['free_coordinates'];k=np.array(r['stiffness']).reshape(n,n);m=np.array(r['mass']).reshape(n,n);l=np.linalg.cholesky(m);b=np.linalg.solve(l,k);white=np.linalg.solve(l,b.T).T;values=np.linalg.eigvalsh((white+white.T)/2);actual=np.array([x['eigenvalue'] for x in r['modes']]);check(np.allclose(actual,values[:len(actual)],rtol=1e-6,atol=1e-6),'Independent LAPACK generalized modes')
  # Independent 3x3 Gauss Q4 mass assembly, then exact sparse constraint pullback.
  if model['profile']!='frame_2d':
   dim=3 if model['profile']=='plate_2d' else 2;full=r['coordinates'];mass=np.zeros((full,full));mesh=r['mesh'];node_index={v['id']:i for i,v in enumerate(mesh['nodes'])};points,weights=np.polynomial.legendre.leggauss(3)
   panels={p['id']:p for p in model['panels']};materials={m['id']:m for m in model['materials']}
   for cell in mesh['cells']:
    cell=dict(cell,nodes=[node_index[id] for id in cell['node_ids']])
    panel=panels[cell['panel_id']];mat=materials[panel['material']];xy=np.array([[mesh['nodes'][i]['x_m'],mesh['nodes'][i]['y_m']] for i in cell['nodes']]);sx=np.array([-1,1,1,-1]);sy=np.array([-1,-1,1,1]);thick=panel['thickness_m']
    for px,wx in zip(points,weights):
     for py,wy in zip(points,weights):
      shape=(1+sx*px)*(1+sy*py)/4;dx=sx*(1+sy*py)/4;dy=sy*(1+sx*px)/4;jac=np.linalg.det(np.array([dx@xy,dy@xy]));local=mat['density_kg_m3']*thick*wx*wy*jac*np.outer(shape,shape)
      for c in range(dim):
       dofs=[i*dim+c for i in cell['nodes']];mass[np.ix_(dofs,dofs)]+=local*(thick*thick/12 if dim==3 and c else 1)
   transform=np.zeros((full,n))
   for i,row in enumerate(r['expansion']):
    for column,value in row:transform[i,int(column)]=value
   expected=transform.T@mass@transform;check(np.allclose(m,expected,rtol=1e-8,atol=1e-10),'Independent quadrature/reference mass pullback')
 rows.append(dict(name=name,profile=model['profile'],free=r['free_coordinates'],mass_kg=r['mass_kg'],frequency_hz=[x['frequency_hz'] for x in r['modes']],seconds=elapsed,model_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),matrix_reference=r['matrices_included']))
 return r

models=[]
for fixture in ['cantilever_nodal','membrane_tension','plate_shelf_patch','ss6_membrane_three_panel','ss6_connected_plate_patch']:
 model=json.loads((ROOT/'examples'/(fixture+'.json')).read_text())
 for panel in model['panels']:panel['divisions_x']=2;panel['divisions_y']=2
 models.append((fixture,model))
for profile in ['membrane_2d','plate_2d']:
 model=chain(profile,count=2,nx=2,ny=2)
 for region in model['regions']:region['rigid']=True
 model['region_supports'][0]['reference']=True
 if profile=='membrane_2d':
  model['region_supports'][0]['dof_mask']=7
  for joint in model['attachments']:joint['dof_mask']=7
 models.append(('reference_'+profile,model))
for name,model in models:
 r=run(model,name)
 dense=copy.deepcopy(model)
 for mat in dense['materials']:mat['density_kg_m3']*=2
 doubled=run(dense,name+'_density2');check(np.allclose([x['frequency_hz'] for x in doubled['modes']],np.array([x['frequency_hz'] for x in r['modes']])/math.sqrt(2),rtol=1e-7),'Density scaling')
# Orthotropic clamped plate rotation covariance and independent spectral solve.
m=plate(4,4,support='clamped',orthotropic=orthotropic(),angle=.31);first=run(m,'ortho_clamped');rot=copy.deepcopy(m);angle=.42
for node in rot['nodes']:
 x,y=node['x_m'],node['y_m'];node['x_m']=math.cos(angle)*x-math.sin(angle)*y;node['y_m']=math.sin(angle)*x+math.cos(angle)*y
rot['panels'][0]['material_angle_rad']+=angle;second=run(rot,'ortho_rotated');check(np.allclose([x['frequency_hz'] for x in first['modes']],[x['frequency_hz'] for x in second['modes']],rtol=1e-7),'Material/model covariance')
# Axial rod, transverse strain constrained with nu=0; lowest mode pi/(2L)*sqrt(E/rho).
errors=[]
for nx in [8,16,32]:
 m=copy.deepcopy(models[1][1]);m['materials'][0]['poisson_ratio']=0;m['panels'][0]['divisions_x']=nx;m['panels'][0]['divisions_y']=1;m['supports']=[];m['region_supports']=[dict(id='left',region='edge3',dof_mask=1),dict(id='bottom',region='edge0',dof_mask=2),dict(id='top',region='edge2',dof_mask=2)];m['regions']=[dict(id='edge'+str(i),panel=m['panels'][0]['id'],edge=i,start=0,end=1,rigid=False) for i in range(4)];m['loads']=[]
 r=run(m,'rod'+str(nx));xs=[v['x_m'] for v in m['nodes']];length=max(xs)-min(xs);mat=m['materials'][0];reference=math.sqrt(mat['youngs_modulus_pa']/mat['density_kg_m3'])/(4*length);error=abs(r['modes'][0]['frequency_hz']/reference-1);errors.append(error);rows[-1].update(reference_hz=reference,continuum_error=error)
check(errors[-1]<.005 and errors[-1]<errors[0]/4,'Rod finest/refinement')
# Independent sine Mindlin solution including BOTH rotary and transverse inertia.
errors=[]
for nx in [4,8,16]:
 m=plate(nx,nx,thickness=.01);r=run(m,'plate_ss'+str(nx));mat=m['materials'][0];thick=.01;nu=mat['poisson_ratio'];E=mat['youngs_modulus_pa'];rho=mat['density_kg_m3'];D=E*thick**3/(12*(1-nu*nu));S=5/6*E/(2*(1+nu))*thick;k=math.pi
 stiffness=np.array([[2*S*k*k,-S*k,S*k],[-S*k,D*k*k*(1+(1-nu)/2)+S,-D*(1+nu)/2*k*k],[S*k,-D*(1+nu)/2*k*k,D*k*k*(1+(1-nu)/2)+S]])
 inertia=np.array([rho*thick,rho*thick**3/12,rho*thick**3/12]);eig=np.linalg.eigvalsh(stiffness/np.sqrt(inertia[:,None]*inertia[None,:]));reference=math.sqrt(eig[0])/(2*math.pi);error=abs(r['modes'][0]['frequency_hz']/reference-1);errors.append(error);rows[-1].update(reference_hz=reference,continuum_error=error,role='finest accuracy' if nx==16 else 'refinement probe')
check(errors[-1]<.005 and errors[-1]<errors[0]/4,'Plate finest/refinement; unchanged0.5% budget')
(a.output/'report.json').write_text(json.dumps(dict(status='pass',scope='SS7.4',ss7_qualified=False,checks=checks,cases=rows,numpy=np.__version__,native=identity(a.binary),sources={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path(__file__),ROOT/'tests/plate_qualification_models.py',ROOT/'tests/ss6_qualification_models.py']}),indent=2)+'\n');print('SS7 independent modal/mass qualification PASS',checks,'checks',len(rows),'cases',flush=True)
