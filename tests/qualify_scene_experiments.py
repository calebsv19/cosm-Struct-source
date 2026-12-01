"""Native/MCP scene authoring, direct edits, independent statics and sampled sweep."""
import argparse,copy,json,math,subprocess,sys,tempfile
from pathlib import Path
from scene_frame_reference import solve as reference
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r/'tools'));from ss4.dispatch import Workbench
from ss4.contracts import Refusal
app=Workbench(a.output,a.binary);checks=0
def check(x):
 global checks
 checks+=1;assert x
def close(x,y,tol=1e-8):check(abs(x-y)<=tol+1e-6*abs(y))
scene=json.loads((r/'examples/bridge_experiment.json').read_text());args=dict(path='experiments/bridge.json',scene=scene,request_id='bridge-author');receipt=app.execute('author_experiment',args);check(app.execute('author_experiment',args)==receipt)
try:app.execute('author_experiment',dict(args,scene=dict(scene,title='Changed')));raise AssertionError('Conflict accepted')
except Refusal as e:check(e.status=='conflict')
for name in ['bridge','deck']:
 scene=json.loads((r/f'examples/{name}_experiment.json').read_text());path=f'experiments/{name}-reference.json';app.execute('author_experiment',dict(path=path,scene=scene,request_id=name+'-reference'))
 for i in range(25):
  position=i/24;result=app.execute('solve_experiment',dict(path=path,force_n=10000,position=position));nodes,reactions,energy=reference(scene,10000,position)
  for node in result['nodes']:
   if node['id'].startswith('ss_move_'):continue
   for key,value in zip(['ux_m','uy_m','rz_rad'],nodes[node['id']]):close(node[key],value)
  for support in result['supports']:
   for key,value in zip(['fx_n','fy_n','mz_nm'],reactions[support['id']]):close(support[key],value,1e-4)
  close(result['strain_energy_j'],energy,1e-7);check(result['force_balance_n']<1e-4 and result['moment_balance_nm']<1e-4)
  if name=='deck':
   mat=scene['model']['materials'][0];sec=scene['model']['sections'][0];x=8*position;close(result['supports'][0]['fy_n'],10000*(1-position),1e-5);h=2.;left=min(3,int(x/h))*h;fraction=(x-left)/h;exact_moment=max(10000*(1-position)*left,10000*(1-position)*(left+h)-10000*(1-fraction)*h);close(result['max_normal_stress_pa'],exact_moment/(sec['width_m']*sec['height_m']**2/6),1e-3)
 for pos in [.25,.5,.75]:
  lo=app.execute('solve_experiment',dict(path=path,force_n=10000,position=pos-1e-6));hi=app.execute('solve_experiment',dict(path=path,force_n=10000,position=pos+1e-6));close(lo['max_normal_stress_pa'],hi['max_normal_stress_pa'],2000);close(lo['max_nodal_displacement_m'],hi['max_nodal_displacement_m'],1e-6)
 sweep=app.execute('sweep_experiment',dict(path=path,force_n=10000,samples=21));check(len(sweep['samples'])==21 and not sweep['physical_time_advance']);check(sweep['peak_stress']==max(sweep['samples'],key=lambda v:v['max_normal_stress_pa']));(a.output/f'{name}-sweep.json').write_text(json.dumps(sweep,indent=2)+'\n')
 # A direct edit of stiffness is reflected on the next validated solve.
 before=app.execute('solve_experiment',dict(path=path,force_n=10000,position=.5));scene['model']['materials'][0]['youngs_modulus_pa']*=.5;(a.output/path).write_text(json.dumps(scene));after=app.execute('solve_experiment',dict(path=path,force_n=10000,position=.5));close(after['max_nodal_displacement_m'],2*before['max_nodal_displacement_m']);close(after['max_normal_stress_pa'],before['max_normal_stress_pa'],1e-3)
# Refine a simply supported deck against the exact point-load compliance/stress.
base=json.loads((r/'examples/deck_experiment.json').read_text());errors=[];position=.43;P=10000.;L=8.;x=position*L;mat=base['model']['materials'][0];sec=base['model']['sections'][0];EI=mat['youngs_modulus_pa']*sec['width_m']*sec['height_m']**3/12
exact_stress=P*x*(L-x)/L/(sec['width_m']*sec['height_m']**2/6)
for segments in [4,8,16,32,64]:
 refined=copy.deepcopy(base);model=refined['model'];model['nodes']=[dict(id=f'n{i}',x_m=L*i/segments,y_m=0) for i in range(segments+1)];template=model['members'][0];model['members']=[dict(template,id=f'beam{i}',node_a=f'n{i}',node_b=f'n{i+1}') for i in range(segments)];model['supports'][1]['node']=f'n{segments}';refined['path']=[f'beam{i}' for i in range(segments)];path=f'experiments/refine{segments}.json';app.execute('author_experiment',dict(path=path,scene=refined,request_id=f'refine{segments}'));v=app.execute('solve_experiment',dict(path=path,force_n=P,position=position));error=abs(v['max_normal_stress_pa']/exact_stress-1);errors.append(error)
 # Analytical deflections for the equivalent adjacent-node force pair, at every node.
 left=min(segments-1,int(position*segments));t=position*segments-left
 def deflect(z,a,p):
  b=L-a
  return -p*b*z*(L*L-b*b-z*z)/(6*L*EI) if z<=a else -p*a*(L-z)*(L*L-a*a-(L-z)**2)/(6*L*EI)
 for n in v['nodes']:close(n['uy_m'],deflect(n['x_m'],L*left/segments,P*(1-t))+deflect(n['x_m'],L*(left+1)/segments,P*t),1e-9)
check(errors[-1]<.02 and errors[-1]<errors[0]/5)
(a.output/'refinement.json').write_text(json.dumps(dict(segments=[4,8,16,32,64],point_load_peak_stress_relative_error=errors,meaning='Conservative nodal transfer converges toward exact point-load stress; finite mesh is an approximation'),indent=2)+'\n')
record_args=dict(path='experiments/bridge-reference.json',force_n=10000,samples=11,request_id='recorded-sweep');record=app.execute('record_experiment_sweep',record_args);check(app.execute('record_experiment_sweep',record_args)==record);check(json.loads((a.output/'experiment_sweeps/recorded-sweep.json').read_text())==record)
for mutate in [lambda v:v['path'].append(v['path'][0]),lambda v:v['controls'].update(position=2),lambda v:v['controls'].update(force_n=-1),lambda v:v.update(extra=True),lambda v:v.update(path=['missing']),lambda v:v['controls'].update(maximum_force_n=1000001)]:
 bad=copy.deepcopy(scene);mutate(bad)
 try:app.execute('author_experiment',dict(path='experiments/bad.json',scene=bad,request_id='bad'));raise AssertionError('Invalid scene accepted')
 except Refusal:check(not (a.output/'experiments/bad.json').exists())
# Real stdio MCP initialization/catalog/author/solve/sweep parity.
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='acceptance',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list')]
for id_,command,arguments in [(3,'author_experiment',dict(path='experiments/mcp.json',scene=scene,request_id='mcp')),(4,'solve_experiment',dict(path='experiments/mcp.json',force_n=10000,position=.5)),(5,'sweep_experiment',dict(path='experiments/mcp.json',force_n=10000,samples=5))]:messages.append(dict(jsonrpc='2.0',id=id_,method='tools/call',params=dict(name=command,arguments=arguments)))
run=subprocess.run([sys.executable,'-B',str(r/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=''.join(json.dumps(x)+'\n' for x in messages),capture_output=True,text=True,timeout=120);check(run.returncode==0);replies=[json.loads(x) for x in run.stdout.splitlines()];check(len(replies)==5);check(all(not v.get('result',{}).get('isError',False) and 'error' not in v for v in replies));check(any(v['name']=='author_experiment' for v in replies[1]['result']['tools']));close(replies[3]['result']['structuredContent']['max_nodal_displacement_m'],after['max_nodal_displacement_m']);(a.output/'mcp.json').write_text(json.dumps(replies,indent=2)+'\n')
report=dict(status='passed',checks=checks,scope='Independent dense planar stiffness/reaction/energy reference, analytical deck stress, boundary continuity, sampled envelope, direct stiffness edit, immutable author replay/refusal and actual stdio MCP author/solve/sweep');(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
