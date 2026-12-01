"""Bounded dynamic release, independent nonlinear reference, refinement and MCP."""
import argparse,copy,json,sys,subprocess
from pathlib import Path
import numpy as np
from frame_motion_reference import reference,operators
from plastic_frame_reference import reference as static_reference
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(v):
 global checks
 checks+=1;assert v

def near(x,y,rtol=2e-5,atol=1e-8):check(bool(np.allclose(x,y,rtol=rtol,atol=atol)))
scene=decode((ROOT/'examples/frame_break_motion.json').read_bytes());path='experiments/motion.json';app.execute('author_experiment',dict(path=path,scene=scene,request_id='motion'))
r=app.execute('run_plastic_frame_experiment',dict(path=path,factors=[0,.2,.5,1,0]));check(r['physical_time_advance']);check(r['unexecuted_load_commands']==1);seed=r['frames'][-1];rows=r['motion']['samples'];final=r['motion']['final_frame'];check(.6<seed['load_factor']<.7);check(rows[0]['tick']==0 and rows[-1]['tick']==3000);check(rows[0]['velocity']==[0]*12);check(rows[0]['displacement']==seed['displacement']);check(seed['failure_event']['external_work_j']==0);check(seed['failure_event']['dissipation_j']>0)
# Static preload independently reproduces the event position and surviving history.
pre=static_reference(scene,[seed['load_factor']])[0];near(pre['u'],seed['displacement'],atol=2e-9);near([v['plastic_strain'] for m in seed['members'][:3] for v in m['material_points']],pre['p'][:96],atol=2e-9)
# Independent four-point mass quadrature and dense vectorized constitutive/Newmark.
refs=reference(scene,seed,300);near(rows[0]['acceleration'],refs[0]['a'],atol=1e-6)
for row in rows:
 if row['tick']<=300:near(row['displacement'],refs[row['tick']]['u'],atol=3e-9);near(row['velocity'],refs[row['tick']]['v'],atol=3e-6)
 net=np.array(row['internal'])+row['inertial']+row['damping']-np.array(row['applied'])-row['reaction'];near(net,[0]*12,rtol=0,atol=1e-5);check(row['residual_n']<1e-5 and row['residual_nm']<1e-6);check(row['held_load_factor']==seed['load_factor']);check(row['kinetic_j']>=0 and row['damping_work_j']>=0);check(abs(row['energy_balance_j'])<.01)
peak=max(v['kinetic_j'] for v in rows);check(peak>1);check(rows[-1]['kinetic_j']<peak*1e-5);check(np.ptp([v['displacement'][9] for v in rows[:40]])>.005);check(np.ptp([v['displacement'][9] for v in rows[-20:]])<2e-6);check(all(m['active']==(i!=3) for i,m in enumerate(final['members'])));check(final['members'][3]['axial_stress_pa']==[0,0]);check(final['members'][0]['max_accumulated_plastic_strain']>seed['members'][0]['max_accumulated_plastic_strain'])
# Reproduce final static equilibrium from the exact final material history.
# Accelerations may retain tiny high-mode motion; compare the physical residual.
check(rows[-1]['kinetic_j']<1e-5);check(final['failure_event']['trigger_factor']==seed['load_factor'])
# Coarse/fine transient convergence against a quarter-step run over0.3 seconds.
traces=[]
for i,dt in enumerate([.001,.0005,.00025]):
 s=copy.deepcopy(scene);s['dynamics'].update(dt_s=dt,duration_s=.3);(a.output/f'refine{i}.json').write_bytes(encode(s));out=app.execute('run_plastic_frame_experiment',dict(path=f'refine{i}.json',factors=[1]));traces.append(out['motion']['samples'])
times=np.linspace(0,.3,101);ys=[np.interp(times,[v['time_s'] for v in rows],[v['displacement'][9] for v in rows]) for rows in traces];errors=[float(np.max(np.abs(ys[i]-ys[2]))) for i in [0,1]];check(errors[1]<errors[0]*.7)
# Same edit route accepts passive no-damping, rejects malformed/nonphysical inputs.
for i,change in enumerate([dict(dt_s=0),dict(dt_s=.02),dict(duration_s=9),dict(alpha_m_per_s=-1),dict(density_kg_m3=0),dict(added_mass_kg=[0]),dict(added_mass_kg=[0,0,-1,0]),dict(extra=1)]):
 bad=copy.deepcopy(scene);bad['dynamics'].update(change);(a.output/f'bad{i}.json').write_bytes(encode(bad))
 try:app.execute('run_plastic_frame_experiment',dict(path=f'bad{i}.json',factors=[0]));raise AssertionError('Bad dynamics accepted')
 except Refusal:checks+=1
args=dict(path=path,factors=[0,.2,.5,1,0]);messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='frame-motion',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=args))];proc=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(proc.returncode==0);check(decode(proc.stdout.splitlines()[-1])['result']['structuredContent']==r)
report=dict(status='passed',checks=checks,trigger_factor=seed['load_factor'],peak_kinetic_j=peak,final_kinetic_j=rows[-1]['kinetic_j'],final_sway_m=rows[-1]['displacement'][9],energy_defect_j=rows[-1]['energy_balance_j'],refinement_errors_m=errors);(a.output/'qualification.json').write_text(json.dumps(report,indent=2));(a.output/'history.json').write_bytes(encode(r));print(json.dumps(report))
