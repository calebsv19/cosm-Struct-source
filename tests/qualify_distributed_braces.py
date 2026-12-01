#!/usr/bin/env python3
"""Independent AD/quadrature and scalar/RK4 checks of distributed-brace records."""
import argparse,json,sys,math
from pathlib import Path
import numpy as np
sys.path[:0]=[str(Path(__file__).resolve().parents[1]/'tools')]
from loaded_braced_assembly import read_record
from distributed_braces import read
import slack_brace_reference as ref
from frame_connections_reference import assemble
from braced_frame_assembly import encoded
from ss4.contracts import digest,require
p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--extra-workspace',type=Path);a=p.parse_args()
report=read(a.workspace);checks=0;cases={};records={};cache={}
def check(condition,message):
 global checks
 checks+=1
 if not condition:raise AssertionError(message)

def authored(r,values,scene):
 ix={v['id']:i for i,v in enumerate(scene['nodes'])};u=np.zeros(3*len(ix))
 for dof,x in zip(r['full_order'],values):u[3*ix[dof['id']]+dof['component']]=x
 return u

def expansion(r,scene):
 ix={v['id']:i for i,v in enumerate(scene['nodes'])};T=np.zeros((3*len(ix),r['free_coordinates']))
 for d,row in zip(r['full_order'],r['expansion']):
  for col,value in row:T[3*ix[d['id']]+d['component'],int(col)]=value
 return T

sources={name:a.workspace for name in report['cases']}
if a.extra_workspace:
 extra=read(a.extra_workspace);check(not set(sources).intersection(extra['cases']),'Distinct extra-case identities');sources.update({name:a.extra_workspace for name in extra['cases']})
for name,source in sources.items():
 record=read_record(source,name);records[name]=record;s=json.loads(record['model_text']);q=json.loads(record['request_text']);r=record['result']
 check(r['status']=='completed',name+' must complete');check(r['completed_ticks']==q['steps'],name+' full tick count')
 check(q.get('brace_geometry')=='distributed' and q['brace_inertia']=='linear','Explicit physical formulation')
 ref.BRACES={v['member']:v['slack_m'] for v in q['braces']};T=expansion(r,s)
 # Separate quadrature/SVD constraints; verify native expansion spans the same
 # physical subspace without treating its coordinate ordering as the oracle.
 key=digest(encoded(dict(nodes=s['nodes'],members=s['members'],supports=s['supports'],connections=s['connections'],masses=q['masses'])))
 if key not in cache:
  base=assemble(s,ref.BRACES);M=ref.mass_matrix(s,q['masses'],ref.BRACES);Z=base['nullspace'];cache[key]=(M,Z)
 M,Z=cache[key]
 check(Z.shape[1]==T.shape[1],'Independent constraint rank')
 check(np.linalg.norm(Z@(Z.T@T)-T)<1e-10,'Independent SVD physical subspace')
 native_m=np.array(r['mass']).reshape(T.shape[1],-1);mr=T.T@M@T
 mass_error=float(np.linalg.norm(native_m-mr)/np.linalg.norm(mr));check(mass_error<1e-11,'Reference-linear quadrature mass')
 np.linalg.cholesky(mr)
 initial=r['samples'][0];max_force=0.;max_energy=0.;min_eigen=math.inf
 for sample in r['samples'][::max(1,len(r['samples'])//4)]:
  u=authored(r,sample['total_u'],s);energy,g,K=ref.evaluate(s,u);ng=authored(r,sample['elastic'],s)
  force_error=float(max(abs(g-ng)));max_force=max(max_force,force_error);max_energy=max(max_energy,abs(energy-sample['strain_energy_j']))
  check(force_error<3e-6,'Independent Jet total internal force')
  check(abs(energy-sample['strain_energy_j'])<2e-7,'Independent energy')
  velocity=T@np.array(sample['v']);acceleration=T@np.array(sample['a'])
  check(abs(float(velocity@M@velocity/2)-sample['kinetic_energy_j'])<2e-7,'Independent kinetic energy')
  check(max(abs(M@acceleration-authored(r,sample['inertial'],s)))<3e-6,'Independent inertia forces')
  kr=T.T@K@T;sc=np.sqrt(np.maximum(abs(np.diag(kr)),max(1e-30,max(abs(np.diag(kr)))*1e-14)));eigen=np.linalg.eigvalsh(kr/sc[:,None]/sc[None,:]);min_eigen=min(min_eigen,float(eigen[0]));check(eigen[0]>-1e-9,'No negative physical tangent at retained samples')
  if sample['tangent_zero_directions']:check(sum(eigen<=1e-9)>=sample['tangent_zero_directions'],'Mechanism rank not hidden')
  for member in sample['members']:
   if not member['brace_state']:continue
   check(member['axial_force_n']>=0 and member['energy_j']>=0,'Unilateral tension and energy')
   check(member['end_moment_nm']==[0,0],'No artificial brace bending')
   if member['brace_state']==1:check(member['axial_force_n']==0 and member['energy_j']==0,'No residual stiffness or slack tension')
  applied=authored(r,sample['applied'],s);damping=authored(r,sample['damping'],s)
  independent_residual=T.T@(g+M@acceleration+damping-applied)
  check(max(abs(independent_residual))<4e-6,'Independent force/inertia equilibrium in admitted subspace')
  # All full-coordinate force balance including inertia/damping/reactions.
  residual=np.array(sample['elastic'])+np.array(sample['inertial'])+np.array(sample['damping'])-np.array(sample['applied'])-np.array(sample['constraint'])
  check(max(abs(residual))<3e-6,'Published full force closure')
 native_k=np.array(r['stiffness']).reshape(T.shape[1],-1);u=authored(r,r['equilibrium_u'],s);energy,g,K=ref.evaluate(s,u)
 tangent_error=float(np.linalg.norm(native_k-T.T@K@T)/max(1.,np.linalg.norm(native_k)));check(tangent_error<1e-11,'Independent held tangent')
 held=np.zeros(len(u));ix={v['id']:i for i,v in enumerate(s['nodes'])}
 for load in s['loads']:held[3*ix[load['target']]:3*ix[load['target']]+3]+=load['components'][:3]
 check(max(abs(T.T@(g-held)))<1.2e-7,'Original held residual, no search stiffness')
 scale=max(1.,r['held_energy_j'],max(x['kinetic_energy_j']+abs(x['external_work_j'])+abs(x['damping_work_j']) for x in r['samples']))
 relative_energy=r['maximum_energy_defect_j']/scale;check(relative_energy<1e-4,'Unchanged relative energy screen')
 row=dict(free_coordinates=r['free_coordinates'],mass_kg=r['mass_kg'],max_ad_force_error_n=max_force,max_ad_energy_error_j=max_energy,mass_relative_error=mass_error,tangent_relative_error=tangent_error,minimum_sampled_scaled_tangent_eigenvalue=min_eigen,relative_energy_defect=relative_energy,peak_incremental_m=r['peak_incremental_translation_m'],switches=r['final']['brace_switches'],mechanism_substeps=r['final']['mechanism_substeps'],maximum_tangent_zero_directions=r['final']['maximum_tangent_zero_directions'])
 if name.startswith('reference'):
  gap=q['braces'][0]['slack_m'];load=-held[4];y=-u[4]
  if load:
   lo,hi=0.,.1
   for _ in range(100):
    mid=(lo+hi)/2;l=math.hypot(1,mid);force=2*4e5*max(l-1-gap,0)*mid/l
    if force<load:lo=mid
    else:hi=mid
   check(abs(y-(lo+hi)/2)<1e-10,'Independent scalar sag equilibrium');row['sag_m']=y
  # Independent scalar RK4 trajectory with exact line mass 8kg and same
  # piecewise-linear authored endpoint forcing. It crosses gap in long case.
  dt=q['dt_s'];sample_times=[x['time_s'] for x in r['samples']]
  def rhs(t,Y):
   j=min(len(q['factors'])-1,int(t/dt));theta=min(1.,max(0.,t/dt-j));previous=0. if not j else q['factors'][j-1];forcing=previous+(q['factors'][j]-previous)*theta;l=math.hypot(1,Y[0]);restoring=2*4e5*max(l-1-gap,0)*Y[0]/l
   return np.array([Y[1],(-load+q['excitation'][4]*forcing-restoring-8*Y[1])/8])
  def integrate(refinement):
   Y=np.array([-y,0.]);t=0.;samples=[Y[0]];h=dt/refinement;target=iter(sample_times[1:]);next_time=next(target,None)
   for j in range(q['steps']*refinement):
    t=j*h;k1=rhs(t,Y);k2=rhs(t+h/2,Y+h*k1/2);k3=rhs(t+h/2,Y+h*k2/2);k4=rhs(t+h,Y+h*k3);Y+=h*(k1+2*k2+2*k3+k4)/6
    if next_time is not None and abs((j+1)*h-next_time)<1e-10:samples.append(Y[0]);next_time=next(target,None)
   return np.array(samples)
  if name.startswith(('reference-switch','reference-cycle')):check(r['final']['brace_switches']>=2 and r['final']['mechanism_substeps']>0,'Slack-to-taut reference must actually switch')
  if name.startswith('reference-cycle'):check(r['final']['brace_switches']>=4,'Cyclic reference must lose tension as well as engage')
  fine=integrate(32);coarse=integrate(16);native=np.array([authored(r,x['total_u'],s)[4] for x in r['samples']]);error=float(max(abs(native-fine)));oracle=float(max(abs(fine-coarse)));check(oracle<1e-9,'Independent RK4 reference refinement');check(error<1e-7,'Native vs independent scalar RK4');row.update(rk4_error_m=error,rk4_reference_change_m=oracle)
 else:
  # Mass and gravity remain the same physical frame.
  check(abs(r['mass_kg']-2529.010208)<1e-5,'Unchanged physical frame mass')
  vertical=sum(x['components'][1] for x in s['loads']);base_force=sum(initial['constraint'][i] for i,d in enumerate(r['full_order']) if d['id'] in ('n00','n01','n02') and d['component']==1)
  check(abs(base_force+vertical)<1e-6,'Complete vertical static load path')
  row['base_vertical_n']=base_force
  roof=[i for i,d in enumerate(r['full_order']) if d['id'] in ('n20','n21','n22') and d['component']==0]
  row['held_roof_sway_m']=float(np.mean(np.array(initial['total_u'])[roof]))
  row['peak_roof_mean_increment_m']=max(abs(float(np.mean((np.array(x['total_u'])-np.array(r['equilibrium_u']))[roof]))) for x in r['samples'])
  row['section_peak_pa']=max(m['maximum_stress_pa'] for m in r['section_envelope']['members'] if not m['axial_only'])
  braces=[m for m in r['section_envelope']['members'] if m['axial_only']]
  row['smooth_brace_section_constitutive_warnings']=[m['id'] for m in braces if m['axial_constitutive_warning']]
  row['brace_section_scope']='Polyline nodal equilibrium and segment N/A are checked; smooth in-segment cut recovery remains a separate approximation.'
  nodes={n['id']:n for n in s['nodes']};members={m['id']:m for m in s['members']};sags=[]
  for parent in sorted({k.rsplit('-e',1)[0] for k in members if k.startswith('brace-')}):
   selected=sorted([m for k,m in members.items() if k.startswith(parent+'-e')],key=lambda m:int(m['id'].rsplit('-e',1)[1]));left,right=selected[0]['node_a'],selected[-1]['node_b']
   def position(node):return np.array([nodes[node]['x_m'],nodes[node]['y_m']])+u[3*ix[node]:3*ix[node]+2]
   start,end=position(left),position(right);chord=end-start;length=np.linalg.norm(chord)
   sags.extend(abs(np.cross(chord,position(m['node_b'])-start))/length for m in selected[:-1])
  row['maximum_held_brace_sag_m']=float(max(sags))

 cases[name]=row;print(name,json.dumps(row),flush=True)
# Time convergence holds geometry and every load/input fixed except dt/sample grid.
time={}
for count in (2,4,8,12):
 x=records[f'vibration-{count}-500us']['result'];y=records[f'vibration-{count}-250us']['result'];check(x['full_order']==y['full_order'],'Common physical time subject');check([s['time_s'] for s in x['samples']]==[s['time_s'] for s in y['samples']],'Common sample times')
 trans=[i for i,d in enumerate(y['full_order']) if d['component']<2];X=np.array([s['total_u'] for s in x['samples']])-np.array(x['equilibrium_u']);Y=np.array([s['total_u'] for s in y['samples']])-np.array(y['equilibrium_u']);error=float(np.max(abs(X[:,trans]-Y[:,trans]))/np.max(abs(Y[:,trans])));check(error<=.002,'Global time motion screen');time[str(count)]=dict(relative_motion=error,limit=.002)
mesh={}
for xcount,ycount in ((2,4),(4,8),(8,12)):
 x=records[f'vibration-{xcount}-250us']['result'];y=records[f'vibration-{ycount}-250us']['result']
 # Host-frame DOFs are unchanged; exclude added brace-interior nodes, which
 # need their own material-coordinate field convergence before continuum claims.
 xi={(d['id'],d['component']):i for i,d in enumerate(x['full_order']) if '-p' not in d['id'] and d['component']<2};yi={(d['id'],d['component']):i for i,d in enumerate(y['full_order'])};XX=np.array([s['total_u'] for s in x['samples']])-np.array(x['equilibrium_u']);YY=np.array([s['total_u'] for s in y['samples']])-np.array(y['equilibrium_u']);ixx=[xi[k] for k in xi];iyy=[yi[k] for k in xi];motion=float(np.max(abs(XX[:,ixx]-YY[:,iyy]))/np.max(abs(YY[:,iyy])))
 mesh[f'{xcount}-{ycount}']=dict(host_motion_relative=motion,host_motion_limit=.02,status='within_screen' if motion<=.02 else 'needs_refinement',scope='Host frame translations only; brace interior convergence separate')
result=dict(schema='distributed_brace_qualification_v1',checks=checks,cases=cases,time=time,mesh=mesh,study_sha256=digest((a.workspace/'summary.json').read_bytes()))
a.output.write_text(json.dumps(result,indent=2)+'\n');print('passed',checks,'checks')
