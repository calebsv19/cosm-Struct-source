"""Independent constitutive/elastic checks and JSON/MCP assignment admission."""
import argparse,copy,json,math,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(value):
 global checks
 checks+=1;assert value

def near(x,y,relative=2e-7,absolute=1e-11):check(abs(x-y)<=absolute+relative*abs(y))
def save(name,s):
 path=name+'.json';(a.output/path).write_bytes(encode(s));return path

def command(force=0,temp=20,gradient=0):return dict(force_n=force,temperature_c=temp,gradient_k=gradient)
def run(s,commands,name='beam'):return app.execute('run_plastic_experiment',dict(path=save(name,s),commands=commands))
beam=decode((ROOT/'examples/material_steel_beam.json').read_bytes());panel=decode((ROOT/'examples/material_cabinet.json').read_bytes());props=beam['material_profiles'][0]['properties'];E=props['youngs_modulus_pa'];Y=props['yield_stress_pa'];H=props['hardening_modulus_pa'];ys=[.1*((i+.5)/16-.5) for i in range(16)];area=.005/16;I=sum(area*y*y for y in ys);xg=.5-1/math.sqrt(12)
r=run(beam,[command(1000)]);f=r['frames'][0];near(f['displacement'][4],-1000/(3*E*I));near(f['displacement'][7],-1000*5/(6*E*I));check(f['peak_accumulated_plastic_strain']==0);near(f['peak_stress_pa'],1000*(1-xg)*max(ys)/I)
# Every point obeys the assigned E/Y/H law on loading and unloading.
r=run(beam,[command(1000),command(32000),command(0)]);loaded=r['frames'][1];last=r['frames'][-1];check(last['peak_accumulated_plastic_strain']>0 and last['displacement'][4]<-1e-5)
for frame in r['frames']:
 for state in frame['material_points']:
  near(state['stress_pa'],E*(state['mechanical_strain']-state['plastic_strain']),absolute=1e-5);check(abs(state['stress_pa'])<=Y+H*state['accumulated_plastic_strain']+1e-4)
check(last['dissipation_j']>0);near(last['dissipation_j'],loaded['dissipation_j'])
stiffer=copy.deepcopy(beam);stiffer['material_profiles'][0]['properties']['youngs_modulus_pa']*=2
near(run(stiffer,[command(1000)])['frames'][0]['displacement'][4],f['displacement'][4]/2)
lowyield=copy.deepcopy(beam);lowyield['material_profiles'][0]['properties']['yield_stress_pa']=2e8
check(run(beam,[command(24000)])['frames'][0]['peak_accumulated_plastic_strain']==0);check(run(lowyield,[command(24000)])['frames'][0]['peak_accumulated_plastic_strain']>0)
hard=copy.deepcopy(beam);hard['material_profiles'][0]['properties']['hardening_modulus_pa']=1e10
check(run(hard,[command(32000)])['frames'][0]['peak_accumulated_plastic_strain']<loaded['peak_accumulated_plastic_strain'])
# Independent free thermal expansion and changed alpha/reference temperature.
for alpha,reference in [(12e-6,293.15),(24e-6,293.15),(12e-6,303.15)]:
 s=copy.deepcopy(beam);s['material_profiles'][0]['properties'].update(expansion_per_k=alpha,reference_temperature_k=reference);v=run(s,[command(temp=60)])['frames'][0];near(v['displacement'][3],alpha*(333.15-reference));near(v['displacement'][6],2*alpha*(333.15-reference));near(v['displacement'][4],0);check(v['peak_accumulated_plastic_strain']==0)
# Surface uses native law unchanged: concrete-material parity and stiffness scaling.
path=save('panel',panel)
def solve(s,force=200,x=.4,y=.6):return app.execute('solve_surface_experiment',dict(path=save('panel-case',s),force_n=force,x=x,y=y))
v=solve(panel);legacy=decode((ROOT/'examples/cabinet_base_experiment.json').read_bytes());plain=solve(legacy);near(v['max_nodal_displacement_m'],plain['max_nodal_displacement_m']);near(v['strain_energy_j'],plain['strain_energy_j']);check(v['material_assignment']['target']=='base')
s=copy.deepcopy(panel);s['material_profiles'][0]['properties']['youngs_modulus_pa']*=2;v2=solve(s);near(v2['max_nodal_displacement_m'],v['max_nodal_displacement_m']/2);near(v2['max_normal_stress_pa'],v['max_normal_stress_pa'])
# Density actually drives authored gravity, not merely metadata.
s=copy.deepcopy(panel);s['model']['gravity_m_s2']=[0,0,-9.81];gravity=solve(s,0);rho=s['material_profiles'][0]['properties']['density_kg_m3'];thickness=s['model']['panels'][0]['thickness_m'];near(sum(x['fz_n'] for x in gravity['supports']),rho*.9*.55*thickness*9.81)
s['material_profiles'][0]['properties']['density_kg_m3']*=2;gravity2=solve(s,0);near(gravity2['max_nodal_displacement_m'],2*gravity['max_nodal_displacement_m'])
# Orthotropic source profile is identical to its explicit concrete native model.
s=decode((ROOT/'examples/material_directional_cabinet.json').read_bytes());directional=solve(s);plain=copy.deepcopy(s);p=plain.pop('material_profiles')[0];plain.pop('material_assignments');plain['model']['materials']=[dict(id=p['id'],**p['properties'])];explicit=solve(plain);near(directional['max_nodal_displacement_m'],explicit['max_nodal_displacement_m']);check(abs(directional['max_nodal_displacement_m']-v['max_nodal_displacement_m'])>1e-6)
# Selection by ID, independent of library order, and optional assessment.
s=copy.deepcopy(beam);extra=copy.deepcopy(s['material_profiles'][0]);extra['id']='unused';extra['properties']['youngs_modulus_pa']*=2;s['material_profiles'].insert(0,extra);near(run(s,[command(1000)])['frames'][0]['displacement'][4],f['displacement'][4]);s['material_assignments'][0]['profile']='unused';near(run(s,[command(1000)])['frames'][0]['displacement'][4],f['displacement'][4]/2)
s=copy.deepcopy(panel);s.pop('assessment');check('serviceability' not in solve(s))
# Authored source identity/metadata and exact idempotent replay through native admission.
for name,s in [('steel',beam),('cabinet',panel)]:
 args=dict(path='experiments/'+name+'.json',scene=s,request_id=name);first=app.execute('author_experiment',args);check(app.execute('author_experiment',args)==first);check(decode((a.output/args['path']).read_bytes())==s);check(app.execute('validate_experiment',dict(path=args['path']))['scene_sha256']==first['scene_sha256'])
# Refusals must not publish a scene or a success receipt.
mutations=[lambda q:q['material_assignments'][0].update(profile='missing'),lambda q:q['material_assignments'][0].update(target='missing'),lambda q:q['material_assignments'].append(q['material_assignments'][0]),lambda q:q['material_profiles'].append(q['material_profiles'][0]),lambda q:q['material_profiles'][0].update(law='fracture'),lambda q:q['material_profiles'][0].update(source=''),lambda q:q['material_profiles'][0].pop('notes'),lambda q:q.update(material_assignments=[]),lambda q:q['material_profiles'][0]['properties'].update(fracture_strain=.01)]
for name,original in [('beam',beam),('panel',panel)]:
 extra=([lambda q:q['material_profiles'][0]['properties'].update(youngs_modulus_pa=0),lambda q:q['material_profiles'][0]['properties'].update(yield_stress_pa=-1),lambda q:q['material_profiles'][0]['properties'].update(hardening_modulus_pa=-1),lambda q:q['material_profiles'][0]['properties'].update(reference_temperature_k=0),lambda q:q['material_profiles'][0]['properties'].update(expansion_per_k=.01)] if name=='beam' else [lambda q:q['material_profiles'][0]['properties'].update(poisson_ratio=.5),lambda q:q['material_profiles'][0]['properties'].update(density_kg_m3=-1),lambda q:q['model'].update(materials=legacy['model']['materials']),lambda q:q['model']['panels'][0].update(material='other')])
 for i,mutate in enumerate(mutations+extra):
  s=copy.deepcopy(original);mutate(s);rid=name+'-bad-'+str(i)
  try:app.execute('author_experiment',dict(path='experiments/'+rid+'.json',scene=s,request_id=rid))
  except Refusal:check(not (a.output/'experiments'/(rid+'.json')).exists() and not (a.output/'experiment_requests'/(rid+'.json')).exists())
  else:raise AssertionError(rid)
for commands in [[],[command()]*65,[command(),command(-1)],[command(),command(temp=201)],[command(),command(gradient=41)]]:
 try:run(beam,commands)
 except Refusal:check(True)
 else:raise AssertionError('Invalid command sequence accepted')
# Actual stdio MCP listing, author and ordered run parity.
args=dict(path='experiments/steel.json',commands=[command(1000),command(32000),command()]);expected=app.execute('run_plastic_experiment',args)
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='profiles',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list',params={}),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='run_plastic_experiment',arguments=args))]
p=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(p.returncode==0);responses=[decode(x) for x in p.stdout.splitlines()];check(any(t['name']=='run_plastic_experiment' for t in responses[-2]['result']['tools']));check(responses[-1]['result']['structuredContent']==expected)
report=dict(status='passed',checks=checks,scope='Independent beam compliance, per-point assigned E/Y/H consistency, thermal alpha/Tref, surface concrete parity, stiffness/density and directional response, strict refusals, immutable author replay and actual MCP',residual_m=last['displacement'][4]);(a.output/'qualification.json').write_bytes(encode(report));print(json.dumps(report))
