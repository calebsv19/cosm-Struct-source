"""Independent staged progressive response, closed JSON and MCP parity checks."""
import argparse,copy,json,sys,subprocess
from pathlib import Path
import numpy as np
from joint_failure_reference import reference
from progressive_reference import run
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode,decode,Refusal
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(v):
 global checks
 checks+=1;assert v

def near(x,y,atol=1e-7,rtol=8e-5):check(bool(np.allclose(x,y,atol=atol,rtol=rtol))), (x,y)
scene=decode((ROOT/'examples/progressive_frame.json').read_bytes());path='experiments/progressive.json';app.execute('author_experiment',dict(path=path,scene=scene,request_id='progressive'));factors=[0,.3,.7,1,0];result=app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors));samples=result['progressive_samples'];check(result['unexecuted_load_commands']==1);check(samples[-1]['event_count']==2);factor=samples[0]['held_load_factor'];lo,hi=.7,1
for _ in range(24):
 mid=(lo+hi)/2
 if reference(scene,[0,.3,.7,mid],1)[-1]['joint_q'][0]>=.003:hi=mid
 else:lo=mid
near(factor,hi,atol=2e-7,rtol=0);pre=reference(scene,[0,.3,.7,hi],1)[-1];refs,events,M=run(scene,hi,pre);check(events[1]['tick']==samples[-1]['events'][1]['tick']);indices=list(range(12))+[14,17]
for row in samples:
 ref=refs[row['tick']];near(np.array(row['generalized_displacement'])[indices],ref['u'],atol=3e-8);near(np.array(row['generalized_velocity'])[indices],ref['v'],atol=5e-6);near(np.array(row['generalized_acceleration'])[indices],ref['a'],atol=.003);check(row['residual_n']<1e-4 and row['residual_nm']<1e-4);check(abs(row['energy_balance_j'])<.01)
 for j,connection in enumerate(row['joints']):
  near(connection['accumulated_plastic_rotation_rad'],ref['q'][-2+j],atol=3e-8);near(connection['plastic_rotation_rad'],ref['p'][-2+j],atol=3e-8)
 if row['tick']:near(row['kinetic_j'],ref['kinetic'],atol=2e-5)
for i,event in enumerate(samples[-1]['events']):near(event['removed_elastic_j'],events[i]['removed'],atol=3e-5);check(event['post_joint_moment_nm'][i]==0)
check(samples[-1]['kinetic_j']<1e-4)
# No secondary: same generalized engine remains a functional first-release run.
one=copy.deepcopy(scene);del one['dynamics']['secondary'];(a.output/'first.json').write_bytes(encode(one));first=app.execute('run_plastic_frame_experiment',dict(path='first.json',factors=[0,1]));check(first['progressive_samples'][-1]['event_count']==1)
for i,change in enumerate([{'dt_s':0},{'alpha_m_per_s':-1},{'secondary':{'end':'a','accumulated_plastic_rotation_rad':.0035}},{'secondary':{'end':'b','accumulated_plastic_rotation_rad':True}},{'secondary':{'end':'b','accumulated_plastic_rotation_rad':.2}},{'extra':1},{'added_mass_kg':[0]}]):
 bad=copy.deepcopy(scene);bad['dynamics'].update(change);name=f'bad{i}.json';(a.output/name).write_bytes(encode(bad))
 try:app.execute('run_plastic_frame_experiment',dict(path=name,factors=[0,1]));raise AssertionError('Invalid dynamics accepted')
 except Refusal:checks+=1
bad=copy.deepcopy(scene);bad['dynamics']['secondary']['accumulated_plastic_rotation_rad']=.002;(a.output/'unordered.json').write_bytes(encode(bad))
try:app.execute('run_plastic_frame_experiment',dict(path='unordered.json',factors=[0,1]));raise AssertionError('Unordered failure accepted')
except Refusal:checks+=1
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='progressive',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=dict(path=path,factors=factors)))];proc=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(proc.returncode==0);check(decode(proc.stdout.splitlines()[-1],limit=32*1024*1024)['result']['structuredContent']==result)
report=dict(status='passed',checks=checks,event_factor=factor,secondary_tick=events[1]['tick'],final_kinetic_j=samples[-1]['kinetic_j'],energy_defect_j=samples[-1]['energy_balance_j']);(a.output/'qualification.json').write_text(json.dumps(report,indent=2));(a.output/'history.json').write_bytes(encode(result));print(json.dumps(report))
