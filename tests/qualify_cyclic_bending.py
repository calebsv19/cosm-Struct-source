"""Frozen cyclic matrix; failures remain failures and cause a nonzero exit."""
import argparse,hashlib,itertools,json,math,subprocess
from pathlib import Path
import cyclic_bending_reference as physical
import yield_region_reference as discrete
import frame_resolution_reference as point
import nonuniform_bending_reference as previous


def main():
 p=argparse.ArgumentParser();p.add_argument('--probe',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--reference',type=Path);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
 root=Path(__file__).parent;raw=(root/'cyclic_bending_contract.json').read_bytes();c=json.loads(raw);t=c['tolerances'];checks=0;failures=[];rows=[];runs={};reference={}
 def check(ok,label):
  nonlocal checks
  checks+=1
  if not ok:failures.append(label)
 def near(x,y,absolute,label,relative=None):check(abs(x-y)<=absolute+(t['relative_discrete'] if relative is None else relative)*abs(y),f'{label}: {x:.10g} vs {y:.10g}')
 def gate(error,key,label):check(error<=t[key],f'{label}/{key}: {error:.9g}')
 check(hashlib.sha256((root/'nonuniform_bending_contract.json').read_bytes()).hexdigest()==c['base_physical_contract_sha256'],'unchanged physical reference')
 # Independently validate the affine history against scalar return mapping at
 # fixed coordinates for prescribed strain reversals, including minor loops.
 history=physical.VIRGIN;ys=[.01*i/64 for i in range(65)];ps=[0.]*65;qs=[0.]*65
 for k in [0,.2,.05,-.1,.07,-.22,0,.15,0]:
  _,updated,energies=physical.trial(k,history,True)
  for i,y in enumerate(ys):
   scalar=point.point_trial(k,y,ps[i],qs[i]);ps[i],qs[i]=scalar[1:3]
   segment=next(s for s in updated if s[0]-1e-15<=y<=s[1]+1e-15);pa,pb,qa,qb=segment[2:]
   near(pa*y+pb,ps[i],1e-14,'affine reference plastic strain',0);near(qa*y+qb,qs[i],1e-14,'affine reference accumulated strain',0)
  history=updated
 # A source-bound reference cache is permitted for strict/sanitizer parity.
 source_sha=hashlib.sha256(raw+b''.join((root/name).read_bytes() for name in ['cyclic_bending_reference.py','nonuniform_bending_reference.py','yield_region_reference.py','frame_resolution_reference.py'])).hexdigest()
 if a.reference:
  stored=json.loads(a.reference.read_text());check(stored['source_sha256']==source_sha,'reference cache identity');reference=stored['paths']
 else:
  for name,spec in c['paths'].items():
   coarse=physical.continuous(spec['factors'],spec['peak_force_n'],256);fine=physical.continuous(spec['factors'],spec['peak_force_n'],512)
   for phase,(x,y) in enumerate(zip(coarse,fine)):
    for key in ['elastic_j','hardening_j','dissipation_j','internal_work_j','root_p','root_q']:near(x[key],y[key],t['refinement_absolute'],name+f' reference {phase}/{key}',t['refinement_relative'])
    for sx,sy in zip(x['samples'],y['samples']):
     for j in range(1,4):near(sx[j],sy[j],t['refinement_absolute'],name+' reference field',t['refinement_relative'])
   reference[name]=fine
 # The first positive cycle must reproduce the earlier analytic rectangle
 # reference; only subsequent reverse-flow branches need the new history form.
 monotonic=previous.continuous('plastic',8192)
 for new_phase,old_phase in [(1,3),(2,5)]:
  x,y=reference['positive_repeat'][new_phase],monotonic[old_phase]
  for key in ['elastic_j','hardening_j','dissipation_j','internal_work_j']:near(x[key],y[key],t['refinement_absolute'],'same original physical reference/'+key,t['refinement_relative'])
  for sx,sy in zip(x['samples'],y['samples']):
   for j in [1,2,3]:near(sx[j],sy[j],t['refinement_absolute'],'same original physical field',t['refinement_relative'])
 (a.output/'continuous-reference.json').write_text(json.dumps(dict(source_sha256=source_sha,paths=reference))+'\n')
 for (path_index,(name,spec)),(mesh_index,(mesh,grid)),(section_index,section),inc in itertools.product(enumerate(c['paths'].items()),enumerate(c['meshes'].items()),enumerate(c['sections']),c['increments_per_leg']):
  label=f'{name}-{mesh}-{section}-i{inc}';proc=subprocess.run([str(a.probe),str(path_index),str(mesh_index),str(section_index),str(inc)],capture_output=True,text=True,timeout=30)
  check(proc.returncode==0,label+' refusal '+proc.stderr)
  if proc.returncode:continue
  r=json.loads(proc.stdout);runs[name,mesh,section,inc]=r;(a.output/(label+'.json')).write_text(proc.stdout)
  F=4 if section=='midpoint4' else 8 if section=='midpoint8' else 16;n=len(grid)-1;rule='composite_lobatto16' if section_index==3 else 'midpoint16'
  factors=[0.]
  for x,y in zip(spec['factors'],spec['factors'][1:]):factors += [x+(y-x)*j/inc for j in range(1,inc+1)]
  expected=discrete.discrete(grid,rule,'elastic' if path_index==0 else 'plastic',factors,F)
  check(len(r['frames'])==len(spec['factors']),label+' waypoint count');near(r['physical_mass_kg'],3.925,1e-12,label+' same mass',0)
  W=0.;previous_q=[0.]*(2*n*F);previous_D=0
  for phase,state in enumerate(r['frames']):
   want=expected[phase*inc];tag=label+f'/{phase}';force=spec['peak_force_n']*spec['factors'][phase]
   for j,value in enumerate([0,-force,-.5*force]):near(state['support'][j],value,t['moment_nm'] if j==2 else t['force_n'],tag+' support')
   check(max(map(abs,state['balance']))<=1e-4,tag+' force/moment balance')
   near(state['factor'],spec['factors'][phase],0,tag+' physical waypoint',0)
   for key in ['elastic_j','hardening_j','dissipation_j','internal_work_j']:near(state[key],want[key],t['energy_j'],tag+'/'+key)
   near(state['internal_work_j'],state['elastic_j']+state['hardening_j']+state['dissipation_j'],1e-9,tag+' material work ledger',0)
   check(state['dissipation_j']>=previous_D-1e-10,tag+' nonnegative incremental dissipation');previous_D=state['dissipation_j']
   for i,node in enumerate(want['nodes']):
    for j,value in enumerate(node):near(state['displacement'][3*i+j],value,t['rotation_rad'] if j==2 else t['displacement_m'],tag+' node')
   for sx,sy in zip(state['samples'],want['samples']):
    for j,value in enumerate(sy):near(sx[j],value,t['curvature_per_m'] if j==3 else t['displacement_m'],tag+' field')
   for g,(section_state,section_ref) in enumerate(zip(state['sections'],want['sections'])):
    near(section_state['moment_nm'],section_ref['moment_nm'],t['moment_nm'],tag+' section moment');near(section_state['axial_n'],0,t['force_n'],tag+' section axial');near(section_state['curvature_per_m'],section_ref['curvature_per_m'],t['curvature_per_m'],tag+' section curvature')
    for f,values in enumerate(section_ref['points']):
     actual=state['points'][g*F+f]
     for j,value in enumerate(values):near(actual[j],value,t['stress_pa'] if j==3 else t['strain'],tag+' point history')
     check(actual[2]>=previous_q[g*F+f]-1e-12,tag+' q monotone through reversal');previous_q[g*F+f]=actual[2]
     check(actual[2]+1e-12>=abs(actual[1]),tag+' accumulated vs signed plastic strain')
     check(abs(actual[3])<=physical.Y+physical.H*actual[2]+10,tag+' accepted yield surface')
   for e in range(n):
    ends=[0,-force,-force*(.5-grid[e]),0,force,force*(.5-grid[e+1])]
    for j,value in enumerate(ends):near(state['end_forces'][e][j],value,t['moment_nm'] if j%3==2 else t['force_n'],tag+' member transfer')
   if phase:
    for j in range((phase-1)*inc+1,phase*inc+1):W+=.5*spec['peak_force_n']*(factors[j-1]+factors[j])*(expected[j]['nodes'][-1][1]-expected[j-1]['nodes'][-1][1])
   near(state['external_trapezoid_j'],W,1e-6,tag+' independent external quadrature')
  if path_index==0:
   for state in r['frames']:check(max(p[2] for p in state['points'])<1e-12,label+' elastic reversal retains no plasticity')
   check(abs(r['frames'][-1]['displacement'][3*n+1])<1e-9,label+' elastic zero return')
  if name=='positive_repeat':
   for state in r['frames'][2:]:
    near(state['dissipation_j'],r['frames'][1]['dissipation_j'],1e-8,label+' repeated peak shakedown',0)
    for x,y in zip(state['points'],r['frames'][1]['points']):
     for j in [1,2]:near(x[j],y[j],1e-10,label+' repeated peak plastic state invariant',0)
  row=dict(path=name,mesh=mesh,section=section,increments=inc,tip_m=[s['displacement'][3*n+1] for s in r['frames']],dissipation_j=[s['dissipation_j'] for s in r['frames']],q_max=[max(p[2] for p in s['points']) for s in r['frames']])
  if mesh=='graded8' and section=='composite_lobatto16':
   exact=reference[name];scales={j:max(abs(s['samples'][-1][j]) for s in exact) for j in [1,2]};shape=zero_shape=q_error=energy_error=0.
   for phase,(state,want) in enumerate(zip(r['frames'],exact)):
    error=max(abs(s[j]-w[j])/scales[j] for s,w in zip(state['samples'],want['samples']) for j in [1,2]);shape=max(shape,error);gate(error,'peak_normalized_shape',label)
    if spec['factors'][phase]==0:zero_shape=max(zero_shape,error);gate(error,'peak_normalized_zero_load_shape',label+' zero load')
    if want['root_q']>1e-12:
     error=abs(row['q_max'][phase]/want['root_q']-1);q_error=max(q_error,error);gate(error,'surface_q_relative',label)
    for key in ['elastic_j','hardening_j','dissipation_j']:
     if want[key]>1e-10:
      error=abs(state[key]/want[key]-1);energy_error=max(energy_error,error);gate(error,'dissipation_relative' if key=='dissipation_j' else 'stored_energy_relative',label+'/'+key)
   row.update(peak_normalized_shape=shape,zero_load_shape=zero_shape,surface_q_error=q_error,max_energy_error=energy_error)
   defect=r['frames'][-1]['external_trapezoid_j']-r['frames'][-1]['internal_work_j'];row['external_work_defect_j']=defect
   if inc==6:gate(abs(defect)/max(s['internal_work_j'] for s in r['frames']),'work_defect_over_peak_work',label)
   if name=='full_reversal' and inc==6:
    check(r['rollback_positions']==4,label+' four cancellation/unchanged-owner-output/retry boundaries');check(r['clone_replay_checks']==30,label+' exact clone continuation after negative peak')
    check(r['frames'][1]['points'][15][1]<0<r['frames'][3]['points'][15][1],label+' reverse plastic flow sign')
    check(row['q_max'][3]>row['q_max'][1],label+' reverse flow increases hardening history')
  rows.append(row)
 for (name,mesh,section,inc),run in runs.items():
  for x,y in zip(run['frames'],runs[name,mesh,section,6]['frames']):
   for p0,p1 in zip(x['points'],y['points']):
    for j in range(3):near(p0[j],p1[j],1e-10,'increment history invariance',0)
   for key in ['elastic_j','hardening_j','dissipation_j']:near(x[key],y[key],1e-6,'increment energy invariance',0)
 report=dict(status='failed' if failures else 'passed',checks=checks,cases=len(runs),contract_sha256=hashlib.sha256(raw).hexdigest(),failures=failures,summaries=rows,limits=c['limits'])
 (a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(status=report['status'],checks=checks,cases=len(runs),failures=failures[:25])))
 return bool(failures)
if __name__=='__main__':raise SystemExit(main())
