"""Independent base-equivalent forcing and C2 support/work checkpoint proof."""
import argparse,copy,json,math,sys,tempfile
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import Refusal,encode,digest
from ss7_decimal_reference import PlateReference
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(exist_ok=False,parents=True);checks=0;rows=[]
def check(v,message):
 global checks
 checks+=1;assert v,message

def curve(t,T=.02,A=.001):
 if t>=T:return A,0,0
 x=t/T;return A*x**3*(10-15*x+6*x*x),A/T*30*x*x*(1-x)**2,A/T**2*60*x*(1-x)*(1-2*x)

def full_mass(base,model):
 dim=3 if model['profile']=='plate_2d' else 2;f=base['coordinates'];mass=np.zeros((f,f));mesh=base['mesh'];index={n['id']:i for i,n in enumerate(mesh['nodes'])};panels={p['id']:p for p in model['panels']};materials={m['id']:m for m in model['materials']};g,w=np.polynomial.legendre.leggauss(3);sx=np.array([-1,1,1,-1]);sy=np.array([-1,-1,1,1])
 for cell in mesh['cells']:
  nodes=[index[id] for id in cell['node_ids']];xy=np.array([[mesh['nodes'][i]['x_m'],mesh['nodes'][i]['y_m']] for i in nodes]);panel=panels[cell['panel_id']];mat=materials[panel['material']];thick=panel['thickness_m']
  for x,wx in zip(g,w):
   for y,wy in zip(g,w):
    shape=(1+sx*x)*(1+sy*y)/4;dx=sx*(1+sy*y)/4;dy=sy*(1+sx*x)/4;jac=np.linalg.det(np.array([dx@xy,dy@xy]));local=mat['density_kg_m3']*thick*jac*wx*wy*np.outer(shape,shape)
    for c in range(dim):
     dofs=[i*dim+c for i in nodes];mass[np.ix_(dofs,dofs)]+=local*(thick*thick/12 if dim==3 and c else 1)
 return mass
with tempfile.TemporaryDirectory(prefix='ss7-excitation-') as td:
 root=Path(td)
 for fixture,axis in [('cantilever_nodal',1),('cantilever_nodal',2),('membrane_tension',0),('plate_shelf_patch',0),('plate_shelf_patch',1),('ss6_membrane_three_panel',1),('ss6_connected_plate_patch',0)]:
  model=json.loads((ROOT/'examples'/(fixture+'.json')).read_text())
  for panel in model['panels']:panel['divisions_x']=2;panel['divisions_y']=2
  model['gravity_m_s2']=[0,0,0];(root/'model.json').write_bytes(encode(model));(a.output/(fixture+'.json')).write_bytes(encode(model));print('Excitation',fixture,flush=True)
  with NativeSession(a.binary,root) as s:
   base=s.call('dynamic_baseline',dict(path='model.json'));n=base['free_coordinates'];f=base['coordinates'];m=np.array(base['mass']).reshape(n,n);k=np.array(base['stiffness']).reshape(n,n);transform=np.zeros((f,n))
   for i,row in enumerate(base['expansion']):
    for j,value in row:transform[i,int(j)]=value
   if model['profile']=='frame_2d':ops=s.call('frame_operators',dict(path='model.json'));mass=np.array(ops['mass']).reshape(f,f)
   else:mass=full_mass(base,model)
   gamma=np.array([1. if entry['component']==axis else 0 for entry in base['full_order']]);
   if model['profile']=='frame_2d' and axis==2:
    nodes={x['id']:x for x in model['nodes']};gamma=np.array([1 if e['component']==2 else -nodes[e['id']]['y_m'] if e['component']==0 else nodes[e['id']]['x_m'] for e in base['full_order']])
   if model['profile']=='plate_2d' and axis==1:
    gamma=np.array([base['mesh']['nodes'][i//3]['y_m'] if e['component']==0 else 1 if e['component']==1 else 0 for i,e in enumerate(base['full_order'])]);
   equivalent=-transform.T@mass@gamma;alpha=.3;beta=.000001;damping=alpha*m+beta*k;reference=PlateReference(m,k,damping,equivalent,[0]*n,[0]*n,.0001);history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.02,value=.001)],interpolation='smooth',outside='hold');zero=dict(knots=[dict(time_s=0,value=0),dict(time_s=.1,value=0)],outside='hold');options=dict(path='model.json',expected_tick=0,period=dict(numerator=1,denominator=10000),steps=200,history=zero,damping=dict(alpha_m=alpha,beta_k=beta),support_motions=[dict(support_id='*',component=axis,history=history)]);opened=s.call('dynamic_open',options);tick=0;error=np.zeros(3);norm=np.zeros(3);old_factor=0
   while tick<200:
    result=s.call('dynamic_advance',dict(expected_tick=tick,ticks=min(32,200-tick)))
    for state in result['samples']:
     t=state['time_s'];h,hv,ha=curve(t);factor=ha+alpha*hv;z,acc=reference.advance(old_factor,factor);old_factor=factor
     for j,(key,expected) in enumerate(zip(['u','v','a'],[z[:n],z[n:],acc])):error[j]=max(error[j],np.linalg.norm(np.asarray(state[key])-expected));norm[j]=max(norm[j],np.linalg.norm(expected))
     check(state['relative_residual']<=1e-10,'Driven reduced physical residual');scale=abs(state['full_strain_energy_j'])+abs(state['full_kinetic_energy_j'])+abs(state['applied_work_j'])+abs(state['support_work_j'])+state['full_dissipated_work_j']+abs(state['support_quadrature_defect_j']);check(abs(state['full_energy_balance_j']-state['support_quadrature_defect_j'])<=1e-12+1e-8*scale,'Explicit support quadrature work balance')
    tick=result['checkpoint']['state']['tick']
   reference.close()
   for e,b in zip(error,norm):check(e<=1e-9+1e-6*b,'Independent equivalent-force trace '+str((fixture,e,b)))
   final=s.call('dynamic_read',dict(expected_tick=200,forces=True));last=final['checkpoint']['state'];h,hv,ha=curve(.02)
   for key,offset in [('u',h),('v',hv),('a',ha)]:check(np.allclose(np.array(final['full'][key]),transform@last[key]+gamma*offset,rtol=1e-8,atol=1e-9),'Absolute/relative support kinematics')
   check(final['full']['projected_relative_residual']<=1e-10 and last['full_dissipated_work_j']>0,'Full driven residual and physical damping');rows.append(dict(fixture=fixture,component=axis,free=n,trace_relative_errors=(error/np.maximum(norm,1e-300)).tolist(),support_work_j=last['support_work_j'],raw_energy_balance_j=last['full_energy_balance_j'],support_quadrature_defect_j=last['support_quadrature_defect_j']))
 # Analytic prescribed endpoints have a measurable work-quadrature defect;
 # it must converge under refinement, never be hidden as artificial damping.
 model=json.loads((ROOT/'examples/cantilever_nodal.json').read_text());(root/'model.json').write_bytes(encode(model));defects=[]
 for rate in [10000,20000,40000]:
  config=dict(path='model.json',expected_tick=0,period=dict(numerator=1,denominator=rate),steps=rate//50,history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.1,value=0)],outside='hold'),support_motions=[dict(support_id='*',component=1,history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.02,value=.001)],interpolation='smooth',outside='hold'))])
  with NativeSession(a.binary,root) as s:
   s.call('dynamic_open',config);tick=0
   while tick<config['steps']:
    count=min(64,config['steps']-tick);value=s.call('dynamic_advance',dict(expected_tick=tick,ticks=count));tick+=count
   defects.append(abs(value['checkpoint']['state']['support_quadrature_defect_j']))
 check(defects[2]<.4*defects[1] and defects[1]<.4*defects[0],'Support work quadrature converges with fixed dt refinement')
 # Distinct named-support channels obey superposition and exact constraint guards.
 model=json.loads((ROOT/'examples/cantilever_nodal.json').read_text());(root/'model.json').write_bytes(encode(model));history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.01,value=.001)],interpolation='smooth',outside='hold');motions=[dict(support_id='anchor',component=x,history=history) for x in [0,1]];options=dict(path='model.json',expected_tick=0,period=dict(numerator=1,denominator=10000),steps=30,history=dict(knots=[dict(time_s=0,value=0),dict(time_s=1,value=0)],outside='hold'))
 values=[]
 for channels in [[motions[0]],[motions[1]],motions]:
  with NativeSession(a.binary,root) as s:s.call('dynamic_open',dict(options,support_motions=channels));values.append(s.call('dynamic_advance',dict(expected_tick=0,ticks=30))['checkpoint']['state'])
 for key in ['u','v','a']:check(np.allclose(np.array(values[0][key])+values[1][key],values[2][key],rtol=1e-7,atol=1e-9),'Compatible independent support superposition')
 with NativeSession(a.binary,root) as s:
  original=s.call('dynamic_open',options)
  for channels in [[dict(motions[0],support_id='missing')],[dict(motions[0],history=dict(history,interpolation='linear'))],[motions[0],motions[0]]]:
   try:s.call('dynamic_open',dict(options,support_motions=channels))
   except Refusal:check(s.call('dynamic_read',dict(expected_tick=0))['checkpoint']==original['checkpoint'],'Bad support preserves owner')
   else:raise AssertionError('Invalid support admitted')
contract=json.loads((ROOT/'config/ss7_execution.json').read_text());check(identity(a.binary)['core_version']==contract['core_version'],'Frozen core contract');check(contract['budgets']['physical_relative_residual']==1e-10 and contract['budgets']['matched_discrete_trace_relative']==1e-6,'Frozen budgets')
report=dict(status='pass',scope='SS7.9',ss7_qualified=False,contract=contract,checks=checks,cases=rows,support_quadrature_refinement_j=defects,native=identity(a.binary),numpy=np.__version__,test_sha256=digest(Path(__file__).read_bytes()));(a.output/'report.json').write_bytes(encode(report));print('SS7 support excitation',checks,'checks PASS')
