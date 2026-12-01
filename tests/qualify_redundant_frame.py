"""Independent energy minimizer, static sharing, persistence and stdio MCP."""
import argparse,json,copy,sys,subprocess
from pathlib import Path
import numpy as np
from redundant_frame_reference import reference_failure
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(v):
 global checks
 checks+=1;assert v

def near(x,y,relative=3e-5,absolute=1e-8):check(bool(np.all(np.abs(np.array(x)-y)<=absolute+relative*np.abs(y))))
s=decode((ROOT/'examples/redundant_frame_authored_failure.json').read_bytes());path='experiments/frame.json';app.execute('author_experiment',dict(path=path,scene=s,request_id='frame'));factors=[0,.2,.49,.5,.7,1,.7,0,.3,0];result=app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors));refs=reference_failure(s,factors)
for factor,row,ref in zip(factors,result['frames'],refs):
 near(row['displacement'],ref['u']);near(row['reaction'],ref['reaction'],absolute=.02);check(row['force_balance_n']<.01 and row['moment_balance_nm']<.01);check(row['failure_event']['reached']==(factor>=.5 or row['step']>=4));check(row['failure_event']['criterion']=='prescribed_load_factor')
 points=[p for m in row['members'] for p in m['material_points']];active=np.repeat([m['active'] for m in row['members']],32);near(np.array([p['plastic_strain'] for p in points])[active],ref['p'][active],absolute=3e-9);near(np.array([p['accumulated_plastic_strain'] for p in points])[active],ref['q'][active],absolute=3e-9)
 if row['failure_event']['reached']:
  check(row['members'][3]['active']==False and row['members'][3]['material_field_scope']=='archived_before_member_loss');near(row['members'][3]['local_end_forces_n_nm'],[0]*6);event=row['failure_event'];near(row['internal_work_j'],row['elastic_energy_j']+row['hardening_energy_j']+row['dissipation_j']+event['dissipation_j']);check(event['dissipation_j']>0)
loaded=result['frames'][5];unloaded=result['frames'][7];check(loaded['max_accumulated_plastic_strain']>0);check(unloaded['max_accumulated_plastic_strain']>=loaded['max_accumulated_plastic_strain']);check(max(map(abs,unloaded['displacement']))>1e-6);check(abs(loaded['failure_event']['member_transfers'][0]['after_n_nm'][1])>abs(loaded['failure_event']['member_transfers'][0]['before_n_nm'][1])*2)
# Direct elastic overshoot vs partitioned elastic path gives the same cut load,
# redistribution and event energy; nonlinear paths deliberately retain history.
elastic=copy.deepcopy(s);elastic['material_profiles'][0]['properties']['yield_stress_pa']=8e8
(a.output/'elastic.json').write_bytes(encode(elastic));one=app.execute('run_plastic_frame_experiment',dict(path='elastic.json',factors=[1]))['frames'][0];many=app.execute('run_plastic_frame_experiment',dict(path='elastic.json',factors=[.2,.49,.5,1]))['frames'][-1];near(one['displacement'],many['displacement']);near(one['failure_event']['dissipation_j'],many['failure_event']['dissipation_j'])
# Nonzero survivor and removed-member histories must survive the topology event.
weak=copy.deepcopy(s);left=copy.deepcopy(weak['material_profiles'][0]);left['id']='weak-left';left['properties']['yield_stress_pa']=5e6;brace=copy.deepcopy(left);brace['id']='weak-brace';brace['properties']['yield_stress_pa']=1e7;weak['material_profiles'] += [left,brace]
for assignment in weak['material_assignments']:
 if assignment['target']=='left-column':assignment['profile']='weak-left'
 if assignment['target']=='diagonal':assignment['profile']='weak-brace'
(a.output/'preplastic.json').write_bytes(encode(weak));wf=[.3,.49,.5,.6,0];wr=app.execute('run_plastic_frame_experiment',dict(path='preplastic.json',factors=wf))['frames'];wref=reference_failure(weak,wf);check(wr[1]['members'][0]['max_accumulated_plastic_strain']>0);check(wr[2]['failure_event']['retired_plastic_dissipation_j']>0)
for row,ref in zip(wr,wref):
 near(row['displacement'],ref['u'],absolute=2e-8);near(row['reaction'],ref['reaction'],absolute=.04)
 for index,m in enumerate(row['members']):
  if m['active']:near([p['plastic_strain'] for p in m['material_points']],ref['p'][32*index:32*(index+1)],absolute=3e-9)
 if row['failure_event']['reached']:near(row['internal_work_j'],row['elastic_energy_j']+row['hardening_energy_j']+row['dissipation_j']+row['failure_event']['dissipation_j'])
for i,bad in enumerate([dict(member='missing'),dict(load_factor=0),dict(load_factor=2),dict(source=''),dict(extra=1)]):
 v=copy.deepcopy(s);v['failure'].update(bad);(a.output/('bad'+str(i)+'.json')).write_bytes(encode(v))
 try:app.execute('run_plastic_frame_experiment',dict(path='bad'+str(i)+'.json',factors=[0]));raise AssertionError('Bad member-loss admission')
 except Refusal:checks+=1
# A nonredundant graph refuses removal, never emits a partial batch.
bad=copy.deepcopy(s);bad['members']=bad['members'][:3];bad['material_assignments']=bad['material_assignments'][:3];bad['failure']['member']='roof';(a.output/'unstable.json').write_bytes(encode(bad))
try:app.execute('run_plastic_frame_experiment',dict(path='unstable.json',factors=[.1,.5]));raise AssertionError('Unsupported remainder accepted')
except Refusal:checks+=1
args=dict(path=path,factors=[0,.49,.5,1,0]);expected=app.execute('run_plastic_frame_experiment',args);messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='member-loss',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=args))];p=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(p.returncode==0);responses=[decode(x) for x in p.stdout.splitlines()];check(responses[-1]['result']['structuredContent']==expected)
report=dict(status='passed',checks=checks,post_failure_sway_m=loaded['displacement'][9],residual_sway_m=unloaded['displacement'][9],event=loaded['failure_event']);(a.output/'qualification.json').write_text(json.dumps(report,indent=2));(a.output/'history.json').write_bytes(encode(result));print(json.dumps({k:v for k,v in report.items() if k!='event'}))
