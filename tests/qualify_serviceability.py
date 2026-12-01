"""Whole-span analytic compliance, surface continuum and sampled-grid qualification."""
import argparse,copy,json,math,subprocess,sys
from pathlib import Path
from surface_reference import reference as plate_reference
from scene_frame_reference import solve as dense_frame
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True);app=Workbench(a.output,a.binary);checks=0;mesh=[];grids=[]
def check(x):
 global checks
 checks+=1;assert x
def near(a,b,absolute=1e-9,relative=2e-7):check(abs(a-b)<=absolute+relative*abs(b))
def save(name,scene):(a.output/(name+'.json')).write_bytes(encode(scene));return name+'.json'
def maximum(f,lo,hi):
 for _ in range(100):
  left=(2*lo+hi)/3;right=(lo+2*hi)/3
  if f(left)<f(right):lo=left
  else:hi=right
 z=(lo+hi)/2;return f(z),z
def deflect(z,load_position,P,L,EI):
 b=L-load_position
 return -P*b*z*(L*L-b*b-z*z)/(6*L*EI) if z<=load_position else -P*load_position*(L-z)*(L*L-load_position*load_position-(L-z)**2)/(6*L*EI)
base=decode((ROOT/'examples/deck_serviceability_experiment.json').read_bytes());path=save('deck',base);E=base['model']['materials'][0]['youngs_modulus_pa'];sec=base['model']['sections'][0];EI=E*sec['width_m']*sec['height_m']**3/12;L=8.;P=10000.
for position in [0,.01,.17,.37,.5,.63,.91,1]:
 r=app.execute('solve_experiment',dict(path=path,force_n=P,position=position));svc=r['serviceability'];index=min(3,int(position*4));t=position*4-index
 expected,z=maximum(lambda z:-deflect(z,2*index,P*(1-t),L,EI)-deflect(z,2*(index+1),P*t,L,EI),0,L)
 near(svc['maximum_relative_deflection_m'],expected);near(svc['signed_relative_deflection_m'],-expected);check(svc['maximum_relative_deflection_m']+1e-12>=max(abs(n['uy_m']) for n in r['nodes']))
 if expected>1e-8:near(svc['x_m'],z,2e-6)
 check(svc['limit_exceeded']==(expected>.02));near(sum(n['fy_n'] for n in r['supports']),P,1e-5)
# One member with uniform load: endpoint translations are zero but interior sag is not.
model=decode((ROOT/'examples/uniform_supported_span.json').read_bytes());uniform=dict(schema='structural_sim_experiment_v1',title='Uniform analytical span',model=model,path=['beam'],controls=dict(force_n=0,position=.5,maximum_force_n=10000),assessment=dict(schema='structural_sim_span_assessment_v1',id='uniform',members=['beam'],reference_nodes=['a','b'],deflection_limit_m=0));u=app.execute('solve_experiment',dict(path=save('uniform',uniform),force_n=0,position=.5));m=model['materials'][0];section=model['sections'][0];length=model['nodes'][1]['x_m']-model['nodes'][0]['x_m'];ei=m['youngs_modulus_pa']*section['width_m']*section['height_m']**3/12;near(u['serviceability']['maximum_relative_deflection_m'],5*1000*length**4/(384*ei),1e-12);check(u['max_nodal_displacement_m']==0 and u['serviceability']['maximum_relative_deflection_m']>0);check(u['serviceability']['utilization'] is None and not u['serviceability']['limit_assessed'])
# Spatial mesh convergence toward the true point-load compliance (not merely nodes).
position=.43;exact,_=maximum(lambda z:-deflect(z,L*position,P,L,EI),0,L)
for count in [4,8,16,32,64]:
 s=copy.deepcopy(base);model=s['model'];model['nodes']=[dict(id='n'+str(i),x_m=L*i/count,y_m=0) for i in range(count+1)];template=model['members'][0];model['members']=[dict(template,id='beam'+str(i),node_a='n'+str(i),node_b='n'+str(i+1)) for i in range(count)];model['supports'][1]['node']='n'+str(count);s['path']=[m['id'] for m in model['members']];s['assessment'].update(members=s['path'],reference_nodes=['n0','n'+str(count)]);r=app.execute('solve_experiment',dict(path=save('mesh'+str(count),s),force_n=P,position=position));error=abs(r['serviceability']['maximum_relative_deflection_m']/exact-1);mesh.append(dict(elements=count,relative_error=error))
check(mesh[-1]['relative_error']<.002 and mesh[-1]['relative_error']<mesh[0]['relative_error']/20)
# An asymmetric bridge gives a useful load-grid sensitivity case.
bridge=decode((ROOT/'examples/bridge_serviceability_experiment.json').read_bytes());soft=dict(bridge['model']['materials'][0]);soft['id']='soft-left';soft['youngs_modulus_pa']*=.1;bridge['model']['materials'].append(soft);nodes={n['id']:n for n in bridge['model']['nodes']}
for member in bridge['model']['members']:
 if (nodes[member['node_a']]['x_m']+nodes[member['node_b']]['x_m'])/2<3:member['material']='soft-left'
bridgepath=save('asymmetric',bridge)
# Independent dense global assembly plus nodal Hermite reconstruction, without
# production recovery coefficients or stationary-root logic.
for position in [.17,.43,.79]:
 r=app.execute('solve_experiment',dict(path=bridgepath,force_n=P,position=position));displacements,_,_=dense_frame(bridge,P,position);expected=0
 byid={m['id']:m for m in bridge['model']['members']}
 for name in bridge['path']:
  m=byid[name];aa=nodes[m['node_a']];bb=nodes[m['node_b']];length=bb['x_m']-aa['x_m'];ua=displacements[m['node_a']];ub=displacements[m['node_b']]
  def sag(t):
   w=(1-3*t*t+2*t*t*t)*ua[1]+length*(t-2*t*t+t*t*t)*ua[2]+(3*t*t-2*t*t*t)*ub[1]+length*(-t*t+t*t*t)*ub[2];x=aa['x_m']+length*t;return abs(w-((1-x/8)*displacements['d0'][1]+x/8*displacements['d32'][1]))
  best=max(range(21),key=lambda j:sag(j/20));value,_=maximum(sag,max(0,(best-1)/20),min(1,(best+1)/20));expected=max(expected,value)
 near(r['serviceability']['maximum_relative_deflection_m'],expected,1e-10,2e-6)

for count in [5,9,17,33,65]:
 r=app.execute('sweep_experiment',dict(path=bridgepath,force_n=P,samples=count));peak=r['peak_serviceability_deflection'];check(peak==max(r['samples'],key=lambda v:v['serviceability']['maximum_relative_deflection_m']));grids.append(dict(samples=count,peak_m=peak['serviceability']['maximum_relative_deflection_m'],load_position=peak['position']))
check(all(b['peak_m']>=aa['peak_m']-1e-12 for aa,b in zip(grids,grids[1:])));check(abs(grids[-1]['peak_m']-grids[-2]['peak_m'])<1e-10)
# Cabinet: exact maximum of the represented bilinear field; continuum error remains.
surface=decode((ROOT/'examples/cabinet_serviceability_experiment.json').read_bytes());surface_mesh=[]
for nx,ny in [(8,6),(12,8)]:
 s=copy.deepcopy(surface);s['model']['panels'][0].update(divisions_x=nx,divisions_y=ny);sp=save('surface'+str(nx),s);r=app.execute('solve_surface_experiment',dict(path=sp,force_n=200,x=.5,y=.5));svc=r['serviceability'];near(svc['maximum_relative_deflection_m'],max(abs(n['w_m']) for n in r['nodes']),1e-12);near(svc['x_m'],.45);near(svc['y_m'],.275);ref=plate_reference(s,.5,.5,200);expected=abs(ref['evaluate'](.45,.275));surface_mesh.append(dict(nx=nx,ny=ny,relative_error=abs(svc['maximum_relative_deflection_m']/expected-1)));near(sum(x['fz_n'] for x in r['supports']),200,1e-5)
check(surface_mesh[-1]['relative_error']<.04 and surface_mesh[-1]['relative_error']<surface_mesh[0]['relative_error'])
surfacepath=save('surface',surface);surface_grid=[]
for side in [2,3,5]:
 points=[dict(x=i/(side-1),y=j/(side-1)) for i in range(side) for j in range(side)];r=app.execute('surface_sweep_experiment',dict(path=surfacepath,force_n=200,points=points));surface_grid.append(dict(samples=len(points),peak_m=r['peak_serviceability_deflection']['serviceability']['maximum_relative_deflection_m']))
check(surface_grid[1]['peak_m']>surface_grid[0]['peak_m'] and surface_grid[2]['peak_m']>=surface_grid[1]['peak_m']-1e-12)
# Strict explicit geometry/reference/region admission and no publication on refusal.
for s,mutations in [(base,[lambda q:q['assessment'].update(reference_nodes=['n0','missing']),lambda q:q['assessment']['members'].append('beam0'),lambda q:q['assessment'].update(reference_nodes=['n0','n3']),lambda q:q['assessment'].update(deflection_limit_m=-1),lambda q:q['assessment'].update(extra=1)]),(surface,[lambda q:q['assessment'].update(bounds_uv=[0,0,2,1]),lambda q:q['assessment'].update(reference_nodes=['a','a','d']),lambda q:q['assessment'].update(reference_nodes=['a','b','missing'])])]:
 for mutate in mutations:
  q=copy.deepcopy(s);mutate(q)
  try:app.execute('author_experiment',dict(path='experiments/refused.json',scene=q,request_id='refused'))
  except Refusal:check(not (a.output/'experiments/refused.json').exists())
  else:raise AssertionError('Bad assessment accepted')
# Persisted envelope can be read without scene/native, and corruption refuses.
r=app.execute('record_experiment_sweep',dict(path=path,force_n=P,samples=11,request_id='sealed'));check(app.execute('read_experiment_sweep',dict(request_id='sealed'))==r);check(app.execute('record_experiment_sweep',dict(path=path,force_n=P,samples=11,request_id='sealed'))==r)
reader=[sys.executable,'-B',str(ROOT/'tools/structural_reader.py'),'--workspace',str(a.output),'--experiment-sweep','sealed'];check(decode(subprocess.check_output(reader))==r);file=a.output/'experiment_sweeps/sealed.json';raw=file.read_bytes();corrupt=decode(raw);corrupt['peak_serviceability_deflection']['serviceability']['maximum_relative_deflection_m']*=2;file.write_bytes(encode(corrupt));check(subprocess.run(reader,capture_output=True).returncode==2);file.write_bytes(raw)
# Same commands through actual MCP transport.
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='serviceability',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='read_experiment_sweep',arguments=dict(request_id='sealed')))]
p=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(p.returncode==0);check(decode(p.stdout.splitlines()[-1])['result']['structuredContent']==r)
report=dict(status='passed',checks=checks,mesh=mesh,load_grid=grids,surface_mesh=surface_mesh,surface_load_grid=surface_grid,scope='Independent analytical compliance/quartic uniform load, full field vs nodal, mesh/load-grid sensitivity, continuum plate reference, schema refusal, immutable sealed reopen and MCP');(a.output/'qualification.json').write_bytes(encode(report));print(json.dumps(report))
