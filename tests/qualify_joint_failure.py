"""Independent incremental-energy reference for one joint release and MCP parity."""
import argparse,json,copy,sys,subprocess
from pathlib import Path
import numpy as np
from joint_failure_reference import reference
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(v):
 global checks
 checks+=1;assert v

def near(x,y,rel=5e-5,absolute=1e-8):check(bool(np.allclose(x,y,rtol=rel,atol=absolute)))
scene=decode((ROOT/'examples/joint_failure_frame.json').read_bytes());path='experiments/failure.json';app.execute('author_experiment',dict(path=path,scene=scene,request_id='joint-failure'));factors=[0,.3,.7,1,.5,0,.8];result=app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors));rows=result['frames'];check(not result['physical_time_advance']);criterion=scene['joint_comparison']['failure'];j=0;threshold=criterion['accumulated_plastic_rotation_rad']
# Locate the trigger independently from virgin monotonic controls. Beam material
# stays elastic in this preset, while both connection histories can yield.
lo,hi=.7,1
for _ in range(25):
 mid=(lo+hi)/2;ref=reference(scene,[0,.3,.7,mid],1)[-1]
 if ref['joint_q'][j]>=threshold:hi=mid
 else:lo=mid
pre=reference(scene,[0,.3,.7,hi],1)[-1];post=reference(scene,[hi],1,released_end=j,initial=pre)[-1];refs=reference(scene,[0,.3,.7],1)+reference(scene,[hi,*factors[3:]],1,released_end=j,initial=pre)[1:]
# Same-load static-event work and dissipative remainder are distinct from time
# integration or released kinetic energy (none is represented).
load=np.zeros(len(pre['u']));ids={n['id']:i for i,n in enumerate(scene['nodes'])}
for item in scene['loads']:load[3*ids[item['node']]:3*ids[item['node']]+3]=[item[k] for k in ['fx_n','fy_n','mz_nm']]
W=hi*load@(post['u']-pre['u']);energy=lambda r:r['elastic']+r['hardening']+r['dissipation'];loss=energy(pre)+W-energy(post)
for index,(r,ref) in enumerate(zip(rows,refs)):
 event=r['joint_failure'];check(event['reached']==(index>=3));near(r['displacement'],ref['u'][:12],absolute=3e-8);near(r['reaction'],ref['reaction'][:12],absolute=.03);near(r['elastic_energy_j'],ref['elastic'],absolute=3e-5);near(r['hardening_energy_j'],ref['hardening'],absolute=3e-5);near(r['dissipation_j'],ref['dissipation'],absolute=3e-5);near([v['stress_pa'] for m in r['members'] for v in m['material_points']],ref['stress'],absolute=300);near([v['plastic_strain'] for m in r['members'] for v in m['material_points']],ref['p'],absolute=3e-9);check(r['force_balance_n']<.01 and r['moment_balance_nm']<.01);check(all(m['active'] for m in r['members']))
 for end,joint in enumerate(r['joints']):
  near(joint['plastic_rotation_rad'],ref['joint_p'][end],absolute=3e-8);near(joint['accumulated_plastic_rotation_rad'],ref['joint_q'][end],absolute=3e-8);near(joint['transfer_moment_nm'],ref['joint_moment'][end],absolute=.003);check(joint['failed']==(index>=3 and end==j));near(joint['transfer_moment_nm'],-r['members'][1]['local_end_forces_n_nm'][3*end+2],absolute=.003)
 if index>=3:
  near(event['factor'],hi,rel=0,absolute=2e-7);check(event['factor']-event['safe_factor']<=1e-7);near(event['sampled_rotation_rad'],threshold,absolute=1e-8);near(event['external_work_j'],W,absolute=3e-5);near(event['dissipation_j'],loss,absolute=3e-5);check(event['dissipation_j']>0);near(r['internal_work_j'],energy(ref)+loss,absolute=3e-5);check(r['joints'][j]['transfer_moment_nm']==0)
check(rows[3]['joints'][1]['accumulated_plastic_rotation_rad']>threshold and not rows[3]['joints'][1]['failed']);check(all(rows[i]['joints'][0]['accumulated_plastic_rotation_rad']==rows[3]['joints'][0]['accumulated_plastic_rotation_rad'] for i in range(4,len(rows))))
for i,change in enumerate([dict(case='rigid'),dict(end='c'),dict(accumulated_plastic_rotation_rad=0),dict(accumulated_plastic_rotation_rad=True),dict(accumulated_plastic_rotation_rad=.2),dict(source=''),dict(extra=1)]):
 bad=copy.deepcopy(scene);bad['joint_comparison']['failure'].update(change);name=f'bad{i}.json';(a.output/name).write_bytes(encode(bad))
 try:app.execute('run_plastic_frame_experiment',dict(path=name,factors=[0]));raise AssertionError('Bad failure accepted')
 except Refusal:checks+=1
bad=copy.deepcopy(scene);del bad['joint_comparison']['yielding'];(a.output/'elastic-failure.json').write_bytes(encode(bad))
try:app.execute('run_plastic_frame_experiment',dict(path='elastic-failure.json',factors=[0]));raise AssertionError('Elastic threshold accepted')
except Refusal:checks+=1
# The other authored endpoint is functional, too; never release both ends.
other=copy.deepcopy(scene);other['joint_comparison']['failure']['end']='b';(a.output/'other.json').write_bytes(encode(other));second=app.execute('run_plastic_frame_experiment',dict(path='other.json',factors=[0,1,0]));check(second['frames'][1]['joints'][1]['failed'] and not second['frames'][1]['joints'][0]['failed'])
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='joint-failure',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=dict(path=path,factors=factors)))];proc=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(proc.returncode==0);check(decode(proc.stdout.splitlines()[-1])['result']['structuredContent']==result)
report=dict(status='passed',checks=checks,event_factor=rows[3]['joint_failure']['factor'],independent_event_factor=hi,pre_moments_nm=rows[3]['joint_failure']['pre_joint_moment_nm'],post_moments_nm=rows[3]['joint_failure']['post_joint_moment_nm'],event_dissipation_j=rows[3]['joint_failure']['dissipation_j']);(a.output/'qualification.json').write_text(json.dumps(report,indent=2));(a.output/'history.json').write_bytes(encode(result));print(json.dumps(report))
