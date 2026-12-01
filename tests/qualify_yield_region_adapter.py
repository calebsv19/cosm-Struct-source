"""Actual JSON/MCP admission and legacy-default parity; no Desktop interaction."""
import argparse,copy,json,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode,decode,MAX_RESULT

def main():
 p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--baseline',type=Path);p.add_argument('--matrix',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
 (a.output/'current').mkdir();(a.output/'baseline').mkdir()
 checks=0;app=Workbench(a.output/'current',a.binary);old=Workbench(a.output/'baseline',a.baseline) if a.baseline else None
 def check(ok):
  nonlocal checks
  checks+=1;assert ok
 def near(x,y,atol):check(abs(x-y)<=atol+1e-6*abs(y))
 factors=[0.]
 for x,y in zip([0,.65,.85,1,.5],[.65,.85,1,.5,0]):factors += [x+(y-x)*j/8 for j in range(1,9)]
 template=json.loads((ROOT/'examples/yield_region_plastic.json').read_text())
 for case in ['elastic','plastic']:
  for mesh in ['uniform','graded']:
   for rule in ['midpoint16','composite_lobatto16']:
    scene=copy.deepcopy(template);grid=json.loads((ROOT/'tests/yield_region_contract.json').read_text())['mesh'][mesh]
    for node,x in zip(scene['nodes'],grid):node['x_m']=x
    scene['loads'][0]['fy_n']=1000 if case=='elastic' else 2200
    for member in scene['members']:
     member.pop('section_integration',None)
     if rule!='midpoint16':member['section_integration']=rule
    path=f'experiments/{case}-{mesh}-{rule}.json'
    app.execute('author_experiment',dict(path=path,scene=scene,request_id=f'{case}-{mesh}-{rule}'))
    result=app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors))
    native=json.loads((a.matrix/f'{case}-{mesh}-{rule}-i8.json').read_text())
    for phase,want in enumerate(native['frames']):
     state=result['frames'][phase*8]
     for x,y in zip(state['displacement'],want['displacement']):near(x,y,1e-9)
     for name,key in [('elastic_energy_j','elastic_j'),('hardening_energy_j','hardening_j'),('dissipation_j','dissipation_j')]:near(state[name],want[key],1e-6)
     for e,member in enumerate(state['members']):
      for f,point in enumerate(member['material_points']):
       for j,key in enumerate(['strain','plastic_strain','accumulated_plastic_strain','stress_pa']):near(point[key],want['points'][32*e+f][j],10 if j==3 else 1e-10)
      if rule!='midpoint16':
       check(member['section_integration']==rule)
       
       for key in ['fiber_y_m','fiber_area_m2']:
        for x,y in zip(member[key],native[key]):near(x,y,1e-16)
    if rule=='midpoint16':
     if old:
      old.execute('author_experiment',dict(path=path,scene=scene,request_id=f'{case}-{mesh}-{rule}'))
      check(old.execute('run_plastic_frame_experiment',dict(path=path,factors=factors))==result)
     # Explicit legacy selection has exactly the same numerical/result payload.
     explicit=copy.deepcopy(scene)
     for member in explicit['members']:member['section_integration']='midpoint16'
     newpath=f'experiments/explicit-{case}-{mesh}.json';app.execute('author_experiment',dict(path=newpath,scene=explicit,request_id=f'explicit-{case}-{mesh}'))
     selected=app.execute('run_plastic_frame_experiment',dict(path=newpath,factors=factors));selected.pop('scene_sha256');default=copy.deepcopy(result);default.pop('scene_sha256');check(selected==default)
    if (case,mesh,rule)==('plastic','graded','composite_lobatto16'):
     messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='accuracy',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=dict(path=path,factors=factors)))]
     proc=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output/'current'),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(x) for x in messages),capture_output=True,timeout=30)
     check(proc.returncode==0);check(decode(proc.stdout.splitlines()[-1],limit=MAX_RESULT)['result']['structuredContent']==result)
 # Native closed-schema rejection, including combinations outside this qualification.
 invalid=[]
 for value in [None,1,{},'gauss16','LOBATTO16']:
  s=copy.deepcopy(template);s['members'][0]['section_integration']=value;invalid.append(s)
 s=copy.deepcopy(template);s['members'][0]['extra_field']=1;invalid.append(s)
 # Use an otherwise-valid existing failure scene to prove guarded non-adoption.
 for name in ['large_rotation_frame.json','redundant_frame_failure.json']:
  file=ROOT/'examples'/name
  if file.exists():
   s=json.loads(file.read_text());app.execute('author_experiment',dict(path=f'experiments/base-{name}',scene=s,request_id=f'base-{name[:-5]}'));check(True);s['members'][0]['section_integration']='composite_lobatto16';invalid.append(s)
 for i,s in enumerate(invalid):
  try:app.execute('author_experiment',dict(path=f'experiments/invalid-{i}.json',scene=s,request_id=f'invalid-{i}'))
  except Exception:check(not (a.output/'current/experiments'/f'invalid-{i}.json').exists())
  else:raise AssertionError(('invalid accepted',i))
 report=dict(status='passed',checks=checks,json_cases=8,mcp_cases=1,legacy_exact_histories=4 if old else 0,invalid_cases=len(invalid))
 (a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
if __name__=='__main__':main()
