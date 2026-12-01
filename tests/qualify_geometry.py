"""Large geometry independent energy/elastica, strict JSON and MCP parity."""
import argparse,json,copy,sys,subprocess
from pathlib import Path
import numpy as np
from geometry_reference import solve,elastica
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode,decode,Refusal
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(v):
 global checks
 checks+=1;assert v

scene=decode((ROOT/'examples/large_rotation_frame.json').read_bytes());path='experiments/geometry.json';app.execute('author_experiment',dict(path=path,scene=scene,request_id='geometry'));factors=[0,.1,.3,.5,.75,1,.75,.5,.1,0];result=app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors));u=None
for f,r in zip(factors,result['frames']):
 u,E=solve(scene,f,u);check(np.allclose(u,r['displacement'],atol=5e-8,rtol=3e-6));check(abs(E-r['elastic_energy_j'])<2e-5);check(r['force_balance_n']<.001 and r['moment_balance_nm']<.001);check(r['geometry']['minimum_scaled_tangent_eigenvalue']>1e-10);check(r['max_accumulated_plastic_strain']==0)
check(result['frames'][5]['displacement'][-2]<-.4)
direct=app.execute('run_plastic_frame_experiment',dict(path=path,factors=[0,1,0]));check(np.allclose(direct['frames'][1]['displacement'],result['frames'][5]['displacement'],atol=5e-8));check(abs(direct['frames'][-1]['displacement'][-2])<1e-7)
# Continuum reference at moderate deformation; finite mesh/small local bending
# has a scoped accuracy rather than an exact-elastica claim.
EI=2e11*sum((.02*((f+.5)/16-.5))**2*.05*.02/16 for f in range(16));exact=elastica(600,EI);native=np.array(result['frames'][3]['displacement']);rel=abs(native[-2]-exact[3])/abs(exact[3]);check(rel<.02)
mechanism=decode((ROOT/'examples/mechanism_frame.json').read_bytes());(a.output/'mechanism.json').write_bytes(encode(mechanism));mr=app.execute('run_plastic_frame_experiment',dict(path='mechanism.json',factors=[0,.02,.04,.06,.08,.1,.15,.2,.4,1]));check(mr.get('stopped_at_stability_limit'));check('detected' in mr['stop_reason']);check(mr['final_frame']['geometry']['minimum_scaled_tangent_eigenvalue']>1e-10)
# Corotational progressive dynamics also has a successful non-mechanism case.
stable=copy.deepcopy(mechanism);stable['nodes'][0]['fixed'][2]=stable['nodes'][1]['fixed'][2]=True;stable['dynamics']['duration_s']=.1;stable['dynamics']['dt_s']=.0001;stable['dynamics'].pop('secondary');(a.output/'stable.json').write_bytes(encode(stable));sr=app.execute('run_plastic_frame_experiment',dict(path='stable.json',factors=[0,1]));check(not sr.get('stopped_at_stability_limit'));check(sr['progressive_samples'][-1]['tick']==1000)
for i,change in enumerate([dict(formulation='linear'),dict(maximum_chord_rotation_rad=True),dict(maximum_chord_rotation_rad=0),dict(maximum_chord_rotation_rad=1),dict(extra=2)]):
 bad=copy.deepcopy(scene);bad['geometry'].update(change);name=f'bad{i}.json';(a.output/name).write_bytes(encode(bad))
 try:app.execute('run_plastic_frame_experiment',dict(path=name,factors=[0]));raise AssertionError('Malformed geometry accepted')
 except Refusal:checks+=1
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='geometry',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=dict(path=path,factors=factors)))];proc=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(proc.returncode==0);check(decode(proc.stdout.splitlines()[-1],limit=32*1024*1024)['result']['structuredContent']==result)
report=dict(status='passed',checks=checks,peak_uy_m=result['frames'][5]['displacement'][-2],elastica_relative_error=rel,mechanism_stop=mr['stop_reason'],retained_events=mr['progressive_samples'][-1]['event_count']);(a.output/'qualification.json').write_text(json.dumps(report,indent=2));(a.output/'history.json').write_bytes(encode(result));(a.output/'mechanism-history.json').write_bytes(encode(mr));print(json.dumps(report))
