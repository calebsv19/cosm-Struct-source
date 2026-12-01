"""Actual signed JSON/MCP replay, compatibility and bounded refusal checks."""
import argparse,copy,json,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode,decode,MAX_RESULT,Refusal

def main():
 p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--matrix',type=Path,required=True);p.add_argument('--legacy',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);contract=json.loads((ROOT/'tests/cyclic_bending_contract.json').read_text());checks=0;cases=0
 def check(ok):
  nonlocal checks
  checks+=1;assert ok
 def near(x,y,tol):check(abs(x-y)<=tol+1e-6*abs(y))
 template=json.loads((ROOT/'examples/cyclic_plastic_beam.json').read_text())
 for name,spec in contract['paths'].items():
  factors=[0.]
  for x,y in zip(spec['factors'],spec['factors'][1:]):factors += [x+(y-x)*j/6 for j in range(1,7)]
  for mesh in ['uniform8','graded8']:
   for section in ['midpoint16','composite_lobatto16']:
    scene=copy.deepcopy(template)
    for node,x in zip(scene['nodes'],contract['meshes'][mesh]):node['x_m']=x
    for member in scene['members']:
     if section=='midpoint16':member.pop('section_integration',None)
    scene['loads'][0]['fy_n']=spec['peak_force_n'];path=f'experiments/{name}-{mesh}-{section}.json'
    app.execute('author_experiment',dict(path=path,scene=scene,request_id=f'{name}-{mesh}-{section}'))
    result=app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors));native=json.loads((a.matrix/f'{name}-{mesh}-{section}-i6.json').read_text());check(len(result['frames'])==len(factors));check(not result['physical_time_advance']);cases+=1
    for phase,want in enumerate(native['frames']):
     state=result['frames'][6*phase];near(state['load_factor'],spec['factors'][phase],0)
     for x,y in zip(state['displacement'],want['displacement']):near(x,y,1e-9)
     for key,reference in [('elastic_energy_j','elastic_j'),('hardening_energy_j','hardening_j'),('dissipation_j','dissipation_j')]:near(state[key],want[reference],1e-6)
     for e,member in enumerate(state['members']):
      for f,point in enumerate(member['material_points']):
       for j,key in enumerate(['strain','plastic_strain','accumulated_plastic_strain','stress_pa']):near(point[key],want['points'][32*e+f][j],10 if j==3 else 1e-10)
    if (name,mesh,section)==('full_reversal','graded8','composite_lobatto16'):
     messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='cyclic',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=dict(path=path,factors=factors)))]
     run=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(x) for x in messages),capture_output=True,timeout=30);check(run.returncode==0);check(decode(run.stdout.splitlines()[-1],limit=MAX_RESULT)['result']['structuredContent']==result)
 # Omitted/explicit zero minimum retains old admission and exact result values.
 legacy=json.loads(a.legacy.read_text()) if a.legacy else {}
 for section in ['midpoint16','composite_lobatto16']:
  scene=json.loads((ROOT/'examples/yield_region_plastic.json').read_text())
  for member in scene['members']:
   if section=='midpoint16':member.pop('section_integration',None)
  path=f'experiments/legacy-{section}.json';app.execute('author_experiment',dict(path=path,scene=scene,request_id=f'legacy-{section}'));result=app.execute('run_plastic_frame_experiment',dict(path=path,factors=[0,.65,.85,1,.5,0]))
  if legacy:check(result==legacy[section])
  try:app.execute('run_plastic_frame_experiment',dict(path=path,factors=[0,-.1]))
  except Refusal as error:check(error.status=='invalid_argument')
  else:raise AssertionError('default negative factor accepted')
  scene['controls']['minimum_load_factor']=0;explicit=f'experiments/explicit-{section}.json';app.execute('author_experiment',dict(path=explicit,scene=scene,request_id=f'explicit-{section}'));current=app.execute('run_plastic_frame_experiment',dict(path=explicit,factors=[0,.65,.85,1,.5,0]));current.pop('scene_sha256');result.pop('scene_sha256');check(current==result)
 # Closed bound schema and unqualified combinations refuse before authoring.
 invalid=[]
 for minimum in [None,1,-10.1,'-1',{},True]:
  scene=copy.deepcopy(template);scene['controls']['minimum_load_factor']=minimum;invalid.append(scene)
 scene=copy.deepcopy(template);scene['controls']['load_factor']=-1.01;invalid.append(scene)
 scene=copy.deepcopy(template);scene['controls']['extra']=0;invalid.append(scene)
 for name in ['large_rotation_frame.json','redundant_frame_failure.json','semi_rigid_joint_comparison.json']:
  scene=json.loads((ROOT/'examples'/name).read_text());scene['controls']['minimum_load_factor']=-1;invalid.append(scene)
 for i,scene in enumerate(invalid):
  path=f'experiments/invalid-{i}.json'
  try:app.execute('author_experiment',dict(path=path,scene=scene,request_id=f'invalid-{i}'))
  except Refusal:check(not (a.output/path).exists())
  else:raise AssertionError(('invalid accepted',i))
 path='experiments/bounded.json';scene=copy.deepcopy(template);scene['controls']['minimum_load_factor']=-.5;app.execute('author_experiment',dict(path=path,scene=scene,request_id='bounded'));result=app.execute('run_plastic_frame_experiment',dict(path=path,factors=[0,-.5,0]));check(result['frames'][1]['load_factor']==-.5)
 for factors in [[0,-.5001],[0,1.0001],[0]*65]:
  try:app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors))
  except Refusal:check(True)
  else:raise AssertionError('bound exceeded')
 report=dict(status='passed',checks=checks,json_histories=cases,mcp_histories=1,legacy_exact_histories=len(legacy),invalid_authoring_cases=len(invalid));(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
if __name__=='__main__':main()
