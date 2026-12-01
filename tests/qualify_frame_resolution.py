"""Fixed diagnostic matrix; criteria loaded from the predeclared contract.
Accuracy-budget failures are reported separately from implementation/reference
failures. No failed gate is widened or silently omitted.
"""
import argparse,hashlib,itertools,json,math,subprocess,time
from pathlib import Path
import frame_resolution_reference as ref
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--probe',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);raw=(ROOT/'tests/frame_resolution_contract.json').read_bytes();contract=json.loads(raw);tol=contract['tolerances'];checks=0;failures=[];accuracy=[];runs=[]

def check(ok,label):
 global checks
 checks+=1
 if not ok:failures.append(label)

def near(x,y,absolute,label,relative=None):
 relative=tol['discrete_reference']['relative'] if relative is None else relative;check(abs(x-y)<=absolute+relative*abs(y),f'{label}: native={x:.12g} reference={y:.12g}')

def budget(error,limit,label):
 accuracy.append(dict(label=label,error=error,limit=limit,passed=error<=limit))

def relative(x,y):return abs(x-y)/max(1e-14,abs(y))

discretes={F:ref.discrete_history(F) for F in contract['matrix']['fibers']};continuous=ref.continuous_history();d=tol['discrete_reference'];summaries=[]
for case,n,F,inc in itertools.product(contract['matrix']['cases'],contract['matrix']['members'],contract['matrix']['fibers'],contract['matrix']['increments_per_leg']):
 key=f'{case}-n{n}-f{F}-i{inc}';start=time.monotonic();proc=subprocess.run([str(a.probe),case,str(n),str(F),str(inc)],capture_output=True,text=True,timeout=30)
 if proc.returncode:
  check(False,key+' solver refusal: '+proc.stderr.strip());continue
 result=json.loads(proc.stdout);(a.output/(key+'.json')).write_text(proc.stdout);result['duration_s']=time.monotonic()-start;runs.append(result);check(abs(result['physical_mass_kg']-7850*.05*.02*.5)<1e-12,key+' physical mass');check(len(result['frames'])==5,key+' matching waypoints')
 for phase,r in enumerate(result['frames']):
  prefix=f'{key}/phase{phase}';factor=ref.LEVELS[phase];near(r['factor'],factor,0,prefix+' matching load factor',0);check(r['phase']==phase,prefix+' physical branch label');expected=discretes[F][phase]
  for location,s in [('tip',ref.L),('mid',ref.L/2)]:
   u=ref.elastic(factor,s,F) if case=='elastic_force' else ref.polygon(expected['kappa'],n,s)
   for j in range(3):near(r[location][j],u[j],d['rotation_absolute_rad'] if j==2 else d['displacement_absolute_m'],prefix+f'/{location}/{j}')
  force=100*factor if case=='elastic_force' else 0;moment=force*ref.L if case=='elastic_force' else 1100*factor
  for j,want in enumerate([0,-force,-moment]):near(r['support'][j],want,d['reaction_moment_absolute_nm'] if j==2 else d['reaction_force_absolute_n'],prefix+f'/support/{j}')
  check(r['force_balance_n']<=tol['equilibrium']['force_n'],prefix+' force balance');check(r['moment_balance_nm']<=tol['equilibrium']['moment_nm'],prefix+' moment balance')
  if case=='elastic_force':
   I=sum((ref.DEPTH*((i+.5)/F-.5))**2*ref.B*ref.DEPTH/F for i in range(F));energy=force**2*ref.L**3/(6*ref.E*I);energies=dict(elastic_j=energy,hardening_j=0,dissipation_j=0,internal_work_j=energy)
  else:energies=expected
  for name in ['elastic_j','hardening_j','dissipation_j','internal_work_j']:near(r[name],energies[name],d['energy_absolute_j'],prefix+'/'+name)
  for section in r['sections']:
   station=section['reference_station_m'];M=force*(ref.L-station) if case=='elastic_force' else moment;k=M/(ref.E*I) if case=='elastic_force' else expected['kappa'];near(section['moment_nm'],M,d['section_moment_absolute_nm'],prefix+'/Gauss moment');near(section['axial_n'],0,d['reaction_force_absolute_n'],prefix+'/Gauss axial');near(section['curvature_per_m'],k,d['curvature_absolute_per_m'],prefix+'/Gauss curvature')
  for e,end in enumerate(r['end_forces']):
   want=[0,-force,-force*(ref.L-ref.L*e/n),0,force,force*(ref.L-ref.L*(e+1)/n)] if case=='elastic_force' else [0,0,-moment,0,0,moment]
   for j in range(6):near(end[j],want[j],d['reaction_moment_absolute_nm'] if j%3==2 else d['reaction_force_absolute_n'],prefix+'/member end')
  for i,point in enumerate(r['points']):
   if case=='elastic_force':
    section=i//F;station=r['sections'][section]['reference_station_m'];k=force*(ref.L-station)/(ref.E*I);y=ref.DEPTH*((i%F+.5)/F-.5);want=[-k*y,0,0,-ref.E*k*y]
   else:want=expected['points'][i%F]
   for j in range(4):near(point[j],want[j],d['material_stress_absolute_pa'] if j==3 else d['material_strain_absolute'],prefix+'/material')
 # All continuum errors use the same physical rectangle, not renormalized I.
 peak=result['frames'][2];residual=result['frames'][4];out=dict(case=case,members=n,fibers=F,increments_per_leg=inc,peak_tip=peak['tip'],residual_tip=residual['tip'],peak_dissipation_j=peak['dissipation_j'],residual_dissipation_j=residual['dissipation_j'],external_quadrature_error_j=residual['external_trapezoid_j']-residual['internal_work_j'])
 if case=='elastic_force':out['tip_continuum_relative']=relative(peak['tip'][1],ref.elastic(1,ref.L)[1])
 else:
  out.update(peak_rotation_continuum_relative=relative(peak['tip'][2],ref.arc(continuous[2]['kappa'],ref.L)[2]),residual_rotation_continuum_relative=relative(residual['tip'][2],ref.arc(continuous[4]['kappa'],ref.L)[2]),dissipation_continuum_relative=relative(residual['dissipation_j'],continuous[4]['dissipation_j']))
 summaries.append(out)
# Refinement of one physical path compares matching loading/unloading states.
for case,n,F in itertools.product(contract['matrix']['cases'],contract['matrix']['members'],contract['matrix']['fibers']):
 group=[r for r in runs if (r['case'],r['members'],r['fibers'])==(case,n,F)];base=next((r for r in group if r['increments_per_leg']==8),None)
 if base is None:continue
 for other in group:
  t=tol['increment_sensitivity']
  for x,y in zip(other['frames'],base['frames']):
   for location in ['tip','mid']:
    for j in range(3):near(x[location][j],y[location][j],t['rotation_absolute_rad'] if j==2 else t['displacement_absolute_m'],f'increments/{case}/n{n}/f{F}/{location}/{j}',t['relative'])
   for name in ['elastic_j','hardening_j','dissipation_j']:near(x[name],y[name],t['energy_absolute_j'],f'increments/{case}/n{n}/f{F}/{name}',t['relative'])
# Usable finest-resolution accuracy budgets were fixed before measurements.
for result in [r for r in runs if (r['members'],r['fibers'],r['increments_per_leg'])==(8,16,8)]:
 case=result['case'];c=tol['finest_continuum']
 for phase,label in [(2,'peak'),(4,'residual')]:
  for loc,s in [('tip',ref.L),('mid',ref.L/2)]:
   expected=ref.elastic(ref.LEVELS[phase],s) if case=='elastic_force' else ref.arc(continuous[phase]['kappa'],s)
   if case=='elastic_force' and phase==4:continue
   limit=c['elastic_displacement_rotation_relative'] if case=='elastic_force' else c['plastic_'+label+'_displacement_rotation_relative']
   for j in [1,2]:budget(relative(result['frames'][phase][loc][j],expected[j]),limit,f'{case}/{label}/{loc}/{j}')
 if case=='plastic_couple':
  budget(relative(result['frames'][4]['dissipation_j'],continuous[4]['dissipation_j']),c['plastic_dissipation_relative'],'plastic/dissipation');peak_work=result['frames'][2]['internal_work_j'];error=abs(result['frames'][4]['external_trapezoid_j']-result['frames'][4]['internal_work_j'])/peak_work;budget(error,tol['finest_external_trapezoid_error_over_peak_material_work'],'plastic/external_trapezoid')
mesh=[]
for phase in [2,4]:
 values=[];k=discretes[16][phase]['kappa'];expected=ref.arc(k,ref.L)
 for n in [2,4,8]:
  result=next((r for r in runs if (r['case'],r['members'],r['fibers'],r['increments_per_leg'])==('plastic_couple',n,16,8)),None)
  if result:values.append(math.hypot(*(result['frames'][phase]['tip'][j]-expected[j] for j in [0,1])))
 if len(values)==3:
  ratios=[values[i]/values[i+1] for i in [0,1]];limits=tol['polygon_mesh_error_reduction_ratio'];mesh.append(dict(phase=phase,errors_m=values,ratios=ratios))
  for ratio in ratios:budget(abs(ratio-4),1,'isolated polygon mesh ratio (3..5)')
report=dict(status='passed' if not failures and all(v['passed'] for v in accuracy) else 'qualification_limits_found',matrix_contract_sha256=hashlib.sha256(raw).hexdigest(),cases_completed=len(runs),cases_declared=54,checks=checks,implementation_failures=failures,accuracy_budgets=accuracy,mesh_trends=mesh,summary=summaries,scope='quasistatic fixed paths; no physical timestep or failure prediction; core/JSON/MCP proof layers are reported separately')
(a.output/'qualification.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k not in ['summary']}));raise SystemExit(1 if failures or any(not v["passed"] for v in accuracy) else 0)
