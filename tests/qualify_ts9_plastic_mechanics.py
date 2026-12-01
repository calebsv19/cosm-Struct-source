"""Stage2 independent compliance inversion, balance, refinement and replay."""
import argparse,copy,json,sys,tempfile,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.storage import Workspace
from ss4.contracts import encode,decode,Refusal,digest
from ss9.plastic_examples import create
from ss9.plastic_history import run,read
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True);checks=0;cases={}
def near(actual,expected,absolute=1e-9,relative=3e-7):
 global checks
 assert abs(actual-expected)<=absolute+relative*abs(expected),(actual,expected);checks+=1
def material(strain,old,E,Y,H):
 # Independent inverse compliance: solve in stress, not production strain return.
 plastic,q=old;lo,hi=-1e10,1e10
 for _ in range(90):
  stress=(lo+hi)/2;dq=max(0,(abs(stress)-Y-H*q)/H);pred=stress/E+plastic+(dq if stress>=0 else -dq)
  if pred<strain:lo=stress
  else:hi=stress
 stress=(lo+hi)/2;dq=max(0,(abs(stress)-Y-H*q)/H)
 return stress,plastic+(dq if stress>=0 else -dq),q+dq
for grid in [60,30]:
 work=a.output/('grid-'+str(grid));work.mkdir();trace=create(work,a.thermal_native,grid);ws=Workspace(work)
 for kind in ['free','restrained','loaded','elastic']:
  result=run(ws,a.binary,a.thermal_native,kind+'.json');spec=decode(ws.read(kind+'.json'));doc=decode(ws.read('thermal_plastic_runs/'+kind+'/document.json'));fibers=doc['model']['fibers'];old=[(0.,0.)]*2;previous_q=[0.,0.]
  for i,(frame,step) in enumerate(zip(result['frames'],doc['steps'])):
   T=float.fromhex(trace['samples'][i][0]);eth=12e-6*(T-293.15);moment=step['load'][-1]
   def section(k):return [material(-eth-f['y_m']*k,old[j],f['E_pa'],f['yield_pa'],f['hardening_pa']) for j,f in enumerate(fibers)]
   if kind=='free':k=0;ref=[(0.,0.,0.)]*2
   elif kind=='restrained':k=0;ref=section(k)
   else:
    lo,hi=-.05,.05
    for _ in range(85):
     k=(lo+hi)/2;v=section(k);m=-sum(f['y_m']*f['area_m2']*x[0] for f,x in zip(fibers,v))
     if m<moment:lo=k
     else:hi=k
    k=(lo+hi)/2;ref=section(k)
   for point in frame['points']:
    f=point['fiber'];stress,plastic,q=ref[f]
    for actual,expected,tol in [(point['temperature_k'],T,1e-10),(point['thermal_strain'],eth,1e-12),(point['stress_pa'],stress,.2),(point['plastic_strain'],plastic,1e-10),(point['accumulated_plastic_strain'],q,1e-10),(point['mechanical_strain'],0 if kind=='free' else -eth-fibers[f]['y_m']*k,1e-10)]:near(actual,expected,tol)
   near(frame['displacement'][-2],k/2,1e-9);near(frame['displacement'][-1],k,1e-9)
   if kind=='free':near(frame['displacement'][-3],eth)
   N=sum(f['area_m2']*x[0] for f,x in zip(fibers,ref));near(frame['axial_force_n'][0],N,.001);near(frame['moment_nm'][0],moment,.001)
   for dof in range(3):near(frame['internal'][dof]+frame['internal'][dof+3],0 if dof!=2 else -frame['internal'][1],.001)
   energies=[sum(f['area_m2']*x[0]**2/(2*f['E_pa']) for f,x in zip(fibers,ref)),sum(f['area_m2']*f['hardening_pa']*x[2]**2/2 for f,x in zip(fibers,ref)),sum(f['area_m2']*f['yield_pa']*x[2] for f,x in zip(fibers,ref))]
   for key,expected in zip(['elastic_energy_j','hardening_energy_j','dissipation_j','constitutive_work_j'],[*energies,sum(energies)]):near(frame[key],expected,1e-6)
   assert all(x[2]>=q-1e-12 for x,q in zip(ref,previous_q));checks+=1;previous_q=[x[2] for x in ref];old=[(x[1],x[2]) for x in ref]
  final=result['frames'][-1]
  if kind in ('loaded','restrained'):assert final['dissipation_j']>0
  else:assert final['dissipation_j']==0
  if kind=='loaded':assert abs(final['displacement'][-2])>.001
  if kind=='elastic':assert abs(final['displacement'][-2])<1e-9
  # Same request replay and solver-free reopen preserve all accepted frames/provenance.
  assert run(ws,a.binary,a.thermal_native,kind+'.json')==result and read(ws,kind)==result;checks+=2
  # Deterministic restart is full prefix replay from virgin state, never mixed engines/state.
  prefix=copy.deepcopy(doc);prefix['steps']=prefix['steps'][:len(doc['steps'])//2];input_=work/'prefix.json';output=work/'prefix-frames.json';input_.write_bytes(encode(prefix));output.unlink(missing_ok=True)
  subprocess.run([str(a.binary.parent/'structural_sim_beam_history'),str(input_),str(output)],check=True)
  for expected,actual in zip(result['frames'],decode(output.read_bytes(),32*1024*1024)):
   expected=dict(expected,count=len(prefix['steps']),source_sha256=digest(encode(prefix)));assert expected==actual;checks+=1
  cases[str(grid)+'-'+kind]=dict(residual_tip_m=final['displacement'][-2],dissipation_j=final['dissipation_j'],peak_k=max(float.fromhex(x[0]) for x in trace['samples']),final_k=float.fromhex(trace['samples'][-1][0]))
 # Failed input/cancellation leaves sealed accepted history unchanged.
 before={str(p):p.read_bytes() for p in (work/'thermal_plastic_runs').rglob('*') if p.is_file()}
 try:run(ws,a.binary,a.thermal_native,'loaded.json',lambda:True)
 except Refusal as e:assert e.status=='cancelled';checks+=1
 else:raise AssertionError('Cancellation was accepted')
 raw=ws.read('loaded.json');spec=decode(raw);spec['steps'][-1]['load'][-1]=1e20;(work/'loaded.json').write_bytes(encode(spec))
 try:run(ws,a.binary,a.thermal_native,'loaded.json')
 except Refusal:checks+=1
 else:raise AssertionError('Numerical refusal expected')
 (work/'loaded.json').write_bytes(raw);assert all(Path(p).read_bytes()==v for p,v in before.items());checks+=1
# This compares two genuinely produced heat histories on refined exact sample grids.
coarse=cases['30-loaded']['residual_tip_m'];fine=cases['60-loaded']['residual_tip_m'];error=abs(coarse-fine)/abs(fine);assert error<.12;checks+=1
report=dict(status='passed',stage=2,checks=checks,cases=cases,thermal_time_refinement_relative=error,reference='Independent stress compliance bisection and section moment equilibrium; no global stiffness/Newton reuse',restart='every prefix frame agrees exactly with full replay; saved full replay also exact');(a.output/'result.json').write_bytes(encode(report));print(json.dumps(report))
