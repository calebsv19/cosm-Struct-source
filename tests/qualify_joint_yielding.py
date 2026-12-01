"""Independent coupled plastic/joint energy minimization and actual MCP parity."""
import argparse,copy,json,sys,subprocess
from pathlib import Path
import numpy as np
from joint_reference import reference
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(v):
 global checks
 checks+=1;assert v

def near(x,y,relative=4e-5,absolute=1e-8):check(bool(np.allclose(x,y,rtol=relative,atol=absolute)))
scene=decode((ROOT/'examples/yielding_joint_comparison.json').read_bytes());path='experiments/joints.json';app.execute('author_experiment',dict(path=path,scene=scene,request_id='joint-cases'));factors=[0,.2,.5,1,1,.5,0,.5,0];result=app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors));rows=result['frames'];check(not result['physical_time_advance'] and result['comparison']=='yielding_rotational_joints')
for case in range(3):
 refs=reference(scene,factors,case)
 for step,(row,ref,factor) in enumerate(zip(rows,refs,factors),1):
  r=row['cases'][case];near(r['displacement'],ref['u'][:12],absolute=3e-8);near(r['reaction'],ref['reaction'][:12],absolute=.02);near(r['elastic_energy_j'],ref['elastic'],absolute=2e-5);near(r['joint_elastic_energy_j'],ref['joint_energy'],absolute=2e-6);near(r['hardening_energy_j'],ref['hardening'],absolute=2e-5);near(r['dissipation_j'],ref['dissipation'],absolute=2e-5);check(r['force_balance_n']<.01 and r['moment_balance_nm']<.01);check(r['step']==step)
  near([v['plastic_strain'] for m in r['members'] for v in m['material_points']],ref['p'],absolute=3e-9);near([v['stress_pa'] for m in r['members'] for v in m['material_points']],ref['stress'],absolute=250)
  for end,joint in enumerate(r['joints']):
   check(joint['rigid']==(case==0));delta=0 if case==0 else ref['u'][12+end]-ref['u'][3*(2+end)+2];near(joint['relative_rotation_rad'],delta,absolute=2e-8)
   if case:
    near(joint['plastic_rotation_rad'],ref['joint_p'][end],absolute=2e-8);near(joint['accumulated_plastic_rotation_rad'],ref['joint_q'][end],absolute=2e-8);near(joint['transfer_moment_nm'],joint['stiffness_nm_per_rad']*(joint['relative_rotation_rad']-joint['plastic_rotation_rad']),absolute=1e-7)
   near(joint['transfer_moment_nm'],-r['members'][1]['local_end_forces_n_nm'][3*end+2],absolute=.002)
  near(r['joint_hardening_energy_j'],ref['joint_hardening'],absolute=2e-5);near(r['joint_dissipation_j'],ref['joint_dissipation'],absolute=2e-5);near(r['internal_work_j'],r['elastic_energy_j']+r['hardening_energy_j']+r['dissipation_j'])
# Ordered response is more flexible as the roof connection softens;
# all models see exactly the same admitted force and have separate material history.
loaded=rows[2]['cases'];check(loaded[0]['displacement'][9]<loaded[1]['displacement'][9]<loaded[2]['displacement'][9]);check(abs(loaded[2]['joints'][0]['relative_rotation_rad'])>abs(loaded[1]['joints'][0]['relative_rotation_rad']));check(all(m['max_accumulated_plastic_strain']==0 for row in rows for r in row['cases'] for m in r['members']));check(all(any(abs(j['plastic_rotation_rad'])>1e-5 for j in r['joints']) for r in rows[3]['cases'][1:]));check(all(abs(r['joints'][0]['relative_rotation_rad'])>1e-5 for r in rows[6]['cases'][1:]));check(all(r['joint_dissipation_j']>0 for r in rows[6]['cases'][1:]));check(any(abs(r['displacement'][9])>1e-6 for r in rows[-1]['cases']))
for i,change in enumerate([dict(moderate_nm_per_rad=0),dict(flexible_nm_per_rad=-1),dict(flexible_nm_per_rad=True),dict(flexible_nm_per_rad=1e6),dict(member='unknown'),dict(extra=1),dict(source='')]):
 bad=copy.deepcopy(scene);bad['joint_comparison'].update(change);(a.output/f'bad{i}.json').write_bytes(encode(bad))
 try:app.execute('run_plastic_frame_experiment',dict(path=f'bad{i}.json',factors=[0]));raise AssertionError('Malformed joint comparison accepted')
 except Refusal:checks+=1
bad=copy.deepcopy(scene);bad['failure']=dict(member='roof',plastic_strain=.001,source='demo',notes='invalid combined failure');(a.output/'combined.json').write_bytes(encode(bad))
try:app.execute('run_plastic_frame_experiment',dict(path='combined.json',factors=[0]));raise AssertionError('Combined failure accepted')
except Refusal:checks+=1
for i,change in enumerate([dict(moderate_yield_moment_nm=0),dict(flexible_yield_moment_nm=True),dict(flexible_hardening_nm_per_rad=0),dict(moderate_hardening_nm_per_rad=1e12),dict(extra=1)]):
 bad=copy.deepcopy(scene);bad['joint_comparison']['yielding'].update(change);name=f'bad-yield{i}.json';(a.output/name).write_bytes(encode(bad))
 try:app.execute('run_plastic_frame_experiment',dict(path=name,factors=[0]));raise AssertionError('Malformed yielding accepted')
 except Refusal:checks+=1
args=dict(path=path,factors=factors);messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='joint-comparison',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=args))];proc=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(proc.returncode==0);check(decode(proc.stdout.splitlines()[-1])['result']['structuredContent']==result)
report=dict(status='passed',checks=checks,full_load_sway_m=[r['displacement'][9] for r in rows[3]['cases']],unloaded_sway_m=[r['displacement'][9] for r in rows[-1]['cases']],full_load_joint_rotation_rad=[[j['relative_rotation_rad'] for j in r['joints']] for r in rows[3]['cases']]);(a.output/'qualification.json').write_text(json.dumps(report,indent=2));(a.output/'history.json').write_bytes(encode(result));print(json.dumps(report))
