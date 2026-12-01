"""Independent moving-force dynamics, conservation, refinement and MCP qualification."""
import argparse,copy,json,subprocess,sys
from pathlib import Path
import numpy as np
from vibration_reference import modal_reference,newmark_reference
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.binary=a.binary.resolve();a.output.mkdir(parents=True,exist_ok=False);r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r/'tools'));from ss4.dispatch import Workbench
from ss4.contracts import Refusal
app=Workbench(a.output,a.binary);checks=0
def check(v):
 global checks
 checks+=1;assert v
scene=json.loads((r/'examples/bridge_vibration_experiment.json').read_text())
def run(s,name):
 args=dict(path=f'experiments/{name}.json',scene=s,request_id=name);v=app.execute('author_experiment',args);check(app.execute('author_experiment',args)==v);return v['validation']
v=run(scene,'bridge');samples=v['samples'];times=[v['time_s'] for v in samples];ref=newmark_reference(scene,times);exact,freq=modal_reference(scene,times);peak=max(v['max_nodal_displacement_m'] for v in samples);newmark_error=0;exact_error=0
for row in samples:
 t=row['time_s'];u=np.array(row['nodes'])[:,:3].reshape(-1);newmark_error=max(newmark_error,float(np.max(abs(u-ref[t]))));exact_error=max(exact_error,float(np.max(abs(u.reshape(-1,3)[:,:2]-exact[t].reshape(-1,3)[:,:2]))));check(row['relative_residual']<1e-10);check(abs(row['energy_balance_j'])<1e-8*(1+row['strain_energy_j']+row['kinetic_energy_j']+abs(row['external_work_j'])+row['dissipated_work_j']));check(abs(row['constraint_y_n']-row['inertial_y_n']-row['damping_y_n']-row['force_n'])<1e-4)
check(newmark_error/peak<1e-7)
fine=copy.deepcopy(scene);fine['dynamics']['dt_s']/=2;vf=run(fine,'fine');ft=[v['time_s'] for v in vf['samples']];fe,_=modal_reference(fine,ft);fine_error=max(float(np.max(abs(np.array(v['nodes'])[:,:2]-fe[v['time_s']].reshape(-1,3)[:,:2]))) for v in vf['samples']);print("reference",newmark_error/peak,exact_error/peak,fine_error/peak,"frequencies",freq[:5]);check(fine_error<exact_error);check(exact_error/peak<.08);check(fine_error/peak<.04)
ring=[v for v in samples if v['time_s']>scene['dynamics']['crossing_s']+.05];check(all(v['force_n']==0 for v in ring));mid=v['node_ids'].index('d16');ys=[v['nodes'][mid][1] for v in ring];check(max(ys)>1e-6 and min(ys)<-1e-6);energy=[v['strain_energy_j']+v['kinetic_energy_j'] for v in ring];check(energy[-1]<energy[0]*.5);check(all(b<=a+1e-10 for a,b in zip(energy,energy[1:])))
zero=copy.deepcopy(scene);zero['controls']['force_n']=0;vz=run(zero,'zero');check(all(v['kinetic_energy_j']==v['strain_energy_j']==v['max_nodal_displacement_m']==0 for v in vz['samples']))
undamped=copy.deepcopy(scene);undamped['dynamics']['alpha_m_per_s']=0;vu=run(undamped,'undamped');energies=[v['strain_energy_j']+v['kinetic_energy_j'] for v in vu['samples'] if v['time_s']>1.05];check(max(energies)-min(energies)<1e-8*max(energies))
double=copy.deepcopy(scene);double['controls']['force_n']*=2;vd=run(double,'double');check(abs(vd['sampled_peak_nodal_displacement_m']/peak-2)<1e-8)
for mutate in [lambda s:s['dynamics'].update(dt_s=0),lambda s:s['dynamics'].update(alpha_m_per_s=-1),lambda s:s['dynamics'].update(crossing_s=20),lambda s:s['dynamics'].update(ringdown_s=20),lambda s:s['dynamics'].update(extra=True),lambda s:s['model'].update(gravity_m_s2=[0,-9.81,0]),lambda s:s['model']['members'][0].update(release_a=True)]:
 bad=copy.deepcopy(scene);mutate(bad)
 try:app.execute('author_experiment',dict(path='experiments/bad.json',scene=bad,request_id='bad'));raise AssertionError('invalid vibration accepted')
 except Refusal:check(not (a.output/'experiments/bad.json').exists())
record=app.execute('record_vibration_experiment',dict(path='experiments/bridge.json',request_id='crossing'));check(record==app.execute('record_vibration_experiment',dict(path='experiments/bridge.json',request_id='crossing')));check(json.loads((a.output/'vibration_runs/crossing.json').read_text())==record)
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='vibration-acceptance',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized')]
for i,(name,args) in enumerate([('author_experiment',dict(path='experiments/mcp.json',scene=scene,request_id='mcp')),('solve_vibration_experiment',dict(path='experiments/mcp.json')),('record_vibration_experiment',dict(path='experiments/mcp.json',request_id='mcp-run'))],2):messages.append(dict(jsonrpc='2.0',id=i,method='tools/call',params=dict(name=name,arguments=args)))
proc=subprocess.run([sys.executable,'-B',str(r/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=''.join(json.dumps(x)+'\n' for x in messages),text=True,capture_output=True,timeout=120);check(proc.returncode==0);replies=[json.loads(v) for v in proc.stdout.splitlines()];check(len(replies)==4 and all('error' not in v and not v.get('result',{}).get('isError',False) for v in replies));check(replies[2]['result']['structuredContent']['samples']==samples)
report=dict(status='passed',checks=checks,samples=len(samples),independent_newmark_relative_error=newmark_error/peak,exact_modal_relative_error=exact_error/peak,fine_modal_relative_error=fine_error/peak,first_frequencies_hz=list(freq[:5]),ringdown_midpoint_range_m=[min(ys),max(ys)],energy_decay=energy[-1]/energy[0],scope='Independent K/M assembly, Newmark parity and exact piecewise-linear modal forcing/refinement; full physical energy/residual and dynamic resultant; zero, scaling, undamped conservation, passive decay, refusals and real MCP author/solve/record')
(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
