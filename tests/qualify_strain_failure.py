"""Independent material/energy reference, trigger sensitivity and actual MCP."""
import argparse,copy,json,sys,subprocess
from pathlib import Path
import numpy as np
from plastic_frame_reference import reference
from redundant_frame_reference import reference_failure
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(v):
 global checks
 checks+=1;assert v

def near(x,y,relative=4e-5,absolute=1e-8):check(bool(np.all(np.abs(np.array(x)-y)<=absolute+relative*np.abs(y))))
s=decode((ROOT/'examples/redundant_frame_failure.json').read_bytes());path='experiments/strain.json';app.execute('author_experiment',dict(path=path,scene=s,request_id='strain'));factors=[0,.2,.4,.55,.65,.7,.9,1,.5,0];rows=app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors))['frames'];cut=next(r for r in rows if r['failure_event']['reached']);event=cut['failure_event'];check(event['criterion']=='accumulated_plastic_strain');check(.6<event['trigger_factor']<.7);check(event['sampled_plastic_strain']>=.001);check(abs(event['safe_factor']-event['trigger_factor'])<=1e-7);check(event['sampled_plastic_strain']-.001<1e-8)
# Dense independent BFGS material path through the still-connected frame.
rf=reference(s,[i/2000 for i in range(1,1501)]);qs=[max(r['q'][96:128]) for r in rf];index=next(i for i,q in enumerate(qs) if q>=.001);lo=index/2000;hi=(index+1)/2000;previous=qs[index-1] if index else 0;root=lo+(.001-previous)/(qs[index]-previous)*(hi-lo);check(abs(root-event['trigger_factor'])<2e-6)
scene=copy.deepcopy(s);scene['failure']['load_factor']=root;refs=reference_failure(scene,factors)
for row,ref in zip(rows,refs):
 near(row['displacement'],ref['u'],absolute=3e-8);near(row['reaction'],ref['reaction'],absolute=.04);check(row['force_balance_n']<.01 and row['moment_balance_nm']<.01)
 for i,m in enumerate(row['members']):
  area=s['members'][i]['width_m']*s['members'][i]['height_m'];near(m['axial_stress_pa'],np.array(m['axial_force_n'])/area,absolute=.01)
  if m['active']:
   near([v['plastic_strain'] for v in m['material_points']],ref['p'][32*i:32*(i+1)],absolute=4e-9)
   near([v['stress_pa'] for v in m['material_points']],ref['stress'][32*i:32*(i+1)],absolute=200)
  else:check(m['material_field_scope']=='archived_before_member_loss');near(m['axial_stress_pa'],[0,0]);check(m['current_peak_fiber_stress_pa']==0)
 if row['failure_event']['reached']:near(row['internal_work_j'],row['elastic_energy_j']+row['hardening_energy_j']+row['dissipation_j']+row['failure_event']['dissipation_j'])
pre=rows[1]['members'][3];check(pre['peak_sampled_stress_pa']>1e7 and pre['max_accumulated_plastic_strain']==0);yielded=rows[3]['members'][3];check(0<yielded['max_accumulated_plastic_strain']<.001);check(rows[-1]['failure_event']['reached']);check(rows[-1]['members'][3]['max_accumulated_plastic_strain']>=.001)
# Change yield strength for only the brace: force-trigger factor must change.
strong=copy.deepcopy(s);profile=copy.deepcopy(strong['material_profiles'][0]);profile['id']='strong-brace';profile['properties']['yield_stress_pa']=1e8;strong['material_profiles'].append(profile);strong['material_assignments'][3]['profile']='strong-brace';(a.output/'strong.json').write_bytes(encode(strong));changed=app.execute('run_plastic_frame_experiment',dict(path='strong.json',factors=[1]))['frames'][0];check(changed['failure_event']['reached']);check(changed['failure_event']['trigger_factor']>event['trigger_factor']+.03)
small=copy.deepcopy(s);small['loads'][0]['fx_n']*=.1;small['loads'][0]['fy_n']*=.1;(a.output/'small.json').write_bytes(encode(small));elastic=app.execute('run_plastic_frame_experiment',dict(path='small.json',factors=[.5,1,0]))['frames'];check(all(not r['failure_event']['reached'] for r in elastic));check(elastic[1]['members'][3]['max_accumulated_plastic_strain']==0)
# Same physical threshold under a direct jump and a refined input history.
one=app.execute('run_plastic_frame_experiment',dict(path=path,factors=[1]))['frames'][0];near(one['failure_event']['trigger_factor'],event['trigger_factor'],relative=0,absolute=2e-7);near(one['failure_event']['dissipation_j'],event['dissipation_j'],absolute=1e-4)
for i,change in enumerate([dict(plastic_strain=0),dict(plastic_strain=-1),dict(plastic_strain=.1),dict(plastic_strain=True),dict(load_factor=.5),dict(member='unknown'),dict(extra=1)]):
 bad=copy.deepcopy(s);bad['failure'].update(change);(a.output/f'bad{i}.json').write_bytes(encode(bad))
 try:app.execute('run_plastic_frame_experiment',dict(path=f'bad{i}.json',factors=[0]));raise AssertionError('Malformed strain criterion accepted')
 except Refusal:checks+=1
args=dict(path=path,factors=[0,.2,.55,1,0]);expected=app.execute('run_plastic_frame_experiment',args);messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='strain',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=args))];p=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(p.returncode==0);responses=[decode(x) for x in p.stdout.splitlines()];check(responses[-1]['result']['structuredContent']==expected)
report=dict(status='passed',checks=checks,trigger_factor=event['trigger_factor'],independent_trigger_factor=root,changed_yield_trigger_factor=changed['failure_event']['trigger_factor'],event_dissipation_j=event['dissipation_j'],residual_sway_m=rows[-1]['displacement'][9]);(a.output/'qualification.json').write_text(json.dumps(report,indent=2));(a.output/'history.json').write_bytes(encode(dict(frames=rows)));print(json.dumps(report))
