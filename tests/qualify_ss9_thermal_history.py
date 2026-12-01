"""Real TS9 exports, independent axial references and frozen transport/readback proof."""
import argparse
import copy
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import Refusal, encode, decode, digest
from ss4.dispatch import Workbench
from ss9.examples import create
from ss9.thermal_source import ThermalValidator, THERMAL_LIMIT
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();checks=0;cases=[]

def check(v,message):
 global checks
 checks+=1;assert v,message

def close(x,y,kind='force'):
 floor=dict(displacement=1e-12,force=1e-6,stress=1e-3,energy=1e-10,strain=1e-12)[kind]
 check(abs(x-y)<=floor+1e-9*max(abs(x),abs(y)),f'{kind}: {x} vs {y}')

def refuse(fn,why):
 try:fn()
 except Refusal:check(True,why)
 else:raise AssertionError('Expected refusal: '+why)
 cases.append(why)

a.output.parent.mkdir(parents=True,exist_ok=True)
with tempfile.TemporaryDirectory(prefix='thermal2-proof-',dir=a.output.parent) as td:
 ws=Path(td);spec=create(ws,a.thermal_native);app=Workbench(ws,a.binary,a.thermal_native)
 def write(name,value):
  raw=encode(value);(ws/name).write_bytes(raw);return raw
 def bind(model=None,result=None,s=spec):
  q=copy.deepcopy(s)
  if model is not None:q['model_sha256']=digest(write(q['model_path'],model))
  if result is not None:
   result_raw=result if isinstance(result,bytes) else encode(result);(ws/q['result_path']).write_bytes(result_raw);q['result_sha256']=digest(result_raw);trace=decode(result_raw,THERMAL_LIMIT)['payload']['trace'];q.update(engine=trace['engine'],scenario_digest_fnv1a64=trace['scenario_digest_fnv1a64'],cells=trace['spatial']['cells'],assembly_id=trace['spatial']['assembly_id'])
  write('mapping.json',q);return q
 original_model=decode((ws/'template.json').read_bytes());original_result=(ws/'temperature-history.json').read_bytes()
 preview=app.execute('preview_thermal_history',dict(path='mapping.json'));check(len(preview['model']['members'])==4,'four connected cell segments');check(len(preview['model']['nodes'])==5,'shared internal nodes');check(not (ws/'thermal_runs').exists(),'preview writes no study')
 cases.append('native TS9 validation and explicit contiguous segmented preview')
 def reference(result,restraint='free',spring=0,load=0):
  receipt=result['receipt'];model=decode((ws/result['model_path']).read_bytes());materials={x['id']:x for x in model['materials']};sections={x['id']:x for x in model['sections']};mapping=result['mapping']
  for snapshot in result['snapshots']:
   r=snapshot['result'];members={x['id']:x for x in r['members']};nodes={x['id']:x for x in r['nodes']};lengths=[x['end_m']-x['begin_m'] for x in mapping];ea=[materials[x['material']]['youngs_modulus_pa']*sections[x['section']]['area_m2'] for x in mapping];eps=[members[x['member']]['expansion_per_k']*(members[x['member']]['temperature_k']-members[x['member']]['stress_free_temperature_k']) for x in mapping]
   C=sum(L/k for L,k in zip(lengths,ea));D=sum(L*e for L,e in zip(lengths,eps));u=0 if restraint=='fixed' else (D+load*C)/(1+spring*C);N=-D/C if restraint=='fixed' else load-spring*u
   close(nodes[mapping[-1]['node_b']]['displacement'][0],u,'displacement');x=0
   for row,L,k,e in zip(mapping,lengths,ea,eps):
    x+=L*(e+N/k);m=members[row['member']];close(nodes[row['node_b']]['displacement'][0],x,'displacement');close(m['end_forces'][6],N);close(m['thermal_strain'],e,'strain');close(m['mean_elastic_axial_strain'],N/k,'strain');A=sections[row['section']]['area_m2'];close(m['maximum_tension_pa'],max(0,N/A),'stress');close(m['maximum_compression_pa'],max(0,-N/A),'stress')
   close(nodes[mapping[0]['node_a']]['reaction'][0],-N);close(r['strain_energy_j'],.5*N*N*C+.5*spring*u*u,'energy')
   for f in r['force_balance_n']:close(f,0)
   check(snapshot['physical_time_advance'] is False,'no physical time advancement')
  return result
 free=reference(app.execute('run_thermal_history',dict(path='mapping.json')));check(free==app.execute('run_thermal_history',dict(path='mapping.json')),'exact request replay');cases.append('free cycle equilibria, analytical reference and idempotent publication')
 check(app.execute('read_thermal_history',dict(request_id=spec['request_id']))==free,'frozen readback')
 # Same exact input in actual CLI, agent, MCP and local worker; one dispatcher.
 cli=[sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(ws),'--native',str(a.binary),'--thermal-native',str(a.thermal_native)]
 check(decode(subprocess.check_output(cli+['run_thermal_history','--arguments','{"path":"mapping.json"}']),32*1024*1024)==free,'CLI parity')
 proc=subprocess.run(cli+['agent-stdio'],input=encode(dict(id=1,command='run_thermal_history',arguments=dict(path='mapping.json'))),capture_output=True,check=True)
 check(decode(proc.stdout,32*1024*1024)['result']==free,'agent parity')
 messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='thermal-proof',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized',params={}),dict(jsonrpc='2.0',id=2,method='tools/list',params={}),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='run_thermal_history',arguments=dict(path='mapping.json')))]
 proc=subprocess.run(cli+['mcp-stdio'],input=b''.join(encode(x) for x in messages),capture_output=True,check=True);responses=[decode(x,32*1024*1024) for x in proc.stdout.splitlines()];catalog=responses[1]['result']['tools'];check(next(x for x in catalog if x['name']=='run_thermal_history')['annotations']['readOnlyHint'] is False,'MCP write annotation');check(responses[-1]['result']['structuredContent']==free,'MCP parity')
 worker=[sys.executable,'-B',str(ROOT/'tools/structural_worker.py'),'--workspace',str(ws),'--native',str(a.binary),'--thermal-native',str(a.thermal_native),'--thermal-history','mapping.json']
 check(decode(subprocess.check_output(worker),32*1024*1024)==free,'worker parity');cases.append('actual CLI agent MCP worker parity')
 # No solver or original source needed for offline readback.
 (ws/'template.json').rename(ws/'original-template');(ws/'temperature-history.json').rename(ws/'original-temperature')
 reader=[sys.executable,'-B',str(ROOT/'tools/structural_reader.py'),'--workspace',str(ws),'--thermal-history',spec['request_id']]
 check(decode(subprocess.check_output(reader),32*1024*1024)==free,'independent reader without either engine or source inputs')
 (ws/'original-template').rename(ws/'template.json');(ws/'original-temperature').rename(ws/'temperature-history.json');cases.append('solver-free source-independent readback')
 # Fixed and spring restraints; mechanical load factors never scale thermal strain.
 for mode in ('fixed','spring'):
  for factor in (0,2,-1):
   m=copy.deepcopy(original_model)
   if mode=='fixed':m['supports'].append(dict(id='tipfix',node='b',dof_mask=63))
   else:
    m['nodes'].append(dict(id='ground',xyz_m=[1,0,0]));m['supports'].append(dict(id='groundfix',node='ground',dof_mask=63));m['connections']=[dict(id='spring',node_a='b',node_b='ground',kind=1,dof_mask=1,axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=[0,0,0],offset_b_m=[0,0,0],stiffness=[4e6,0,0,0,0,0])]
   if mode=='spring':m['loads']=[dict(id='force',target='b',kind=0,local=0,values=[100,0,0,0,0,0])]
   q=copy.deepcopy(spec);q.update(request_id=mode+str(factor).replace('-','minus'),load_factor=factor);bind(m,s=q)
   reference(app.execute('run_thermal_history',dict(path='mapping.json')),mode,4e6 if mode=='spring' else 0,100*factor if mode=='spring' else 0)
 cases.append('full and physical spring restraint with independent load-factor superposition')
 # Nonuniform two-material thermal field and mechanical material jump; exact rational sample times.
 scenario=decode((ROOT/'examples/thermal_history_scenario.json').read_bytes());scenario.update(step_num=10,step_den=3,steps=60)
 first=scenario['layers'][0];first.update(cells=2,thickness_m=.4);second=dict(first,id='layer-2',thickness_m=.6,cv_min=1e6,cv_max=1e6,k_min=100,k_max=100);scenario['layers'].append(second)
 for phase,powers in zip(scenario['power_schedule'],[[10,0],[0,3],[0,0]]):phase['power_w']=powers
 owner=ThermalValidator(a.thermal_native)
 try:
  owner.call('inspect',{});owner.call('replace',dict(scenario=scenario));owner.call('step',dict(steps=60));owner.call('result_export',dict(path=str(ws/'multi.json')))
 finally:owner.close()
 multi=(ws/'multi.json').read_bytes();m=copy.deepcopy(original_model);m['materials'].append(dict(m['materials'][0],id='soft',youngs_modulus_pa=7e10,shear_modulus_pa=2.8e10));m['supports'].append(dict(id='tipfix',node='b',dof_mask=63))
 q=copy.deepcopy(spec);q.update(request_id='multi',samples=[0,1,20,21,40,41,60]);q['layers'].append(dict(layer_id='layer-2',material='soft',section='sec',stress_free_temperature_k=290,expansion_per_k=-23e-6));q=bind(m,multi,q)
 result=reference(app.execute('run_thermal_history',dict(path='mapping.json')),'fixed');check(result['snapshots'][1]['time_num']==10 and result['snapshots'][1]['time_den']==3,'exact rational time');cases.append('nonuniform two-material heating cooling field and explicit distinct Tref/signed alpha')
 baseline_q=copy.deepcopy(q);baseline_raw=(ws/'mapping.json').read_bytes()
 # Rotation and reversal of the explicitly authored geometric span.
 for name,coords,axis in [('rotated',[[2,3,4],[2,4,4]],1),('reversed',[[1,0,0],[0,0,0]],0)]:
  mm=copy.deepcopy(original_model)
  for n,xyz in zip(mm['nodes'],coords):n['xyz_m']=xyz
  if axis==1:mm['members'][0]['local_y_hint']=[0,0,1]
  qq=copy.deepcopy(spec);qq['request_id']=name;bind(mm,original_result,qq);rr=app.execute('run_thermal_history',dict(path='mapping.json'))
  for snap,old in zip(rr['snapshots'],free['snapshots']):
   tip=next(n for n in snap['result']['nodes'] if n['id']=='b');expected=next(n for n in old['result']['nodes'] if n['id']=='b')['displacement'][0];close(tip['displacement'][axis],expected if name=='rotated' else -expected,'displacement')
 cases.append('explicit world rotation and reverse orientation')
 # Both admitted resource edges:64 exact samples and64 physical cells.
 for name,cell_count,step_count,samples in [('max-samples',1,63,list(range(64))),('max-solved-cells',42,60,[60]),('max-cells',64,60,[60])]:
  scenario=decode((ROOT/'examples/thermal_history_scenario.json').read_bytes());scenario['layers'][0]['cells']=min(cell_count,16);scenario['steps']=step_count;scenario['power_schedule'][-1]['end_step']=step_count
  if cell_count>16:
   counts=[16,16,10] if cell_count==42 else [16]*4
   scenario['layers']=[dict(scenario['layers'][0],id='layer-'+str(i+1),cells=n,thickness_m=([.25,.25,.5][i] if cell_count==42 else .25)) for i,n in enumerate(counts)]
   for phase in scenario['power_schedule']:phase['power_w']*=len(counts)
  owner=ThermalValidator(a.thermal_native)
  try:
   owner.call('inspect',{});owner.call('replace',dict(scenario=scenario));owner.call('step',dict(steps=step_count));owner.call('result_export',dict(path=str(ws/(name+'.json'))))
  finally:owner.close()
  q=copy.deepcopy(spec);q.update(request_id=name,samples=samples)
  if cell_count>16:q['layers']=[dict(q['layers'][0],layer_id='layer-'+str(i+1)) for i in range(len(counts))]
  bind(original_model,(ws/(name+'.json')).read_bytes(),q)
  if cell_count==64:
   check(len(app.execute('preview_thermal_history',dict(path='mapping.json'))['mapping'])==64,'64-cell preview admitted')
   rr=reference(app.execute('run_thermal_history',dict(path='mapping.json')));check(rr['snapshots'][0]['result']['free_coordinates']==384,'64-segment static tier admitted');continue
  rr=reference(app.execute('run_thermal_history',dict(path='mapping.json')));check(len(rr['snapshots'])==len(samples) and len(rr['mapping'])==cell_count,'admitted resource edge')
 cases.append('64 stored samples and64 solved segments; static384 coordinate tier')
 # A deliberately changed mesh requires a new scenario and explicit full bounds.
 old=copy.deepcopy(spec);scenario=decode((ROOT/'examples/thermal_history_scenario.json').read_bytes());scenario['layers'][0]['cells']=8
 owner=ThermalValidator(a.thermal_native)
 try:
  owner.call('inspect',{});owner.call('replace',dict(scenario=scenario));owner.call('step',dict(steps=60));owner.call('result_export',dict(path=str(ws/'remesh.json')))
 finally:owner.close()
 remesh=(ws/'remesh.json').read_bytes();old.update(result_sha256=digest(remesh),request_id='oldmesh');(ws/'temperature-history.json').write_bytes(remesh);write('mapping.json',old)
 refuse(lambda:app.execute('run_thermal_history',dict(path='mapping.json')),'stale mesh scenario')
 fresh=bind(original_model,remesh,dict(spec,request_id='newmesh'));reference(app.execute('run_thermal_history',dict(path='mapping.json')));cases.append('explicit re-mesh rebinding succeeds')
 # Restore final multi-field source for refusal matrix.
 bind(m,multi,baseline_q)
 mutations=[('axis',lambda q:q.update(axis='through_thickness')),('assembly',lambda q:q.update(assembly_id='other')),('engine',lambda q:q.update(engine='0'*64)),('scenario',lambda q:q.update(scenario_digest_fnv1a64='0'*16)),('result hash',lambda q:q.update(result_sha256='0'*64)),('model hash',lambda q:q.update(model_sha256='0'*64)),('missing coverage',lambda q:q['cells'].pop()),('bounds',lambda q:q['cells'][0].update(end_m=.123)),('material provenance',lambda q:q['cells'][0].update(material_source='other')),('reordered cells',lambda q:q['cells'].reverse()),('duplicate layer',lambda q:q['layers'].append(q['layers'][0])),('missing layer',lambda q:q['layers'].pop()),('unknown material',lambda q:q['layers'][0].update(material='missing')),('unknown section',lambda q:q['layers'][0].update(section='missing')),('negative Tref',lambda q:q['layers'][0].update(stress_free_temperature_k=-1)),('thermal strain bound',lambda q:q['layers'][0].update(expansion_per_k=1)),('out-of-history sample',lambda q:q.update(samples=[61])),('fractional sample',lambda q:q.update(samples=[.5])),('duplicate sample',lambda q:q.update(samples=[0,0])),('unordered samples',lambda q:q.update(samples=[1,0])),('sample budget',lambda q:q.update(samples=list(range(65)))),('unsupported field',lambda q:q.update(interpolate=True)),('path escape',lambda q:q.update(result_path='../outside'))]
 for name,change in mutations:
  bad=copy.deepcopy(baseline_q);bad['request_id']='refused';change(bad);write('mapping.json',bad)
  refuse(lambda:app.execute('run_thermal_history',dict(path='mapping.json')),name)
  check(not (ws/'thermal_runs/refused').exists(),'invalid candidate publishes nothing')
 # Pinned IDs alone do not admit re-meshing or physical mismatch.
 for name,change in [('wrong length',lambda mm:mm['nodes'][1].update(xyz_m=[2,0,0])),('wrong area',lambda mm:mm['sections'][0].update(area_m2=.001)),('released ends',lambda mm:mm['members'][0].update(release_b=8)),('member load',lambda mm:mm['loads'].append(dict(id='line',kind=1,target='beam',local=1,values=[1,0,0,0,0,0]))),('generated ID collision',lambda mm:mm['nodes'].append(dict(id='ts9_node_1',xyz_m=[0,0,0])))]:
  badm=copy.deepcopy(m);change(badm);bad=copy.deepcopy(baseline_q);bad['request_id']='refused';bind(badm,s=bad);refuse(lambda:app.execute('run_thermal_history',dict(path='mapping.json')),name);check(not (ws/'thermal_runs/refused').exists(),'physical mismatch publishes nothing')
 bind(m,multi,baseline_q)
 # Duplicate JSON and nonfinite constants refuse before any native call.
 (ws/'mapping.json').write_bytes(baseline_raw[:-2]+b',"axis":"along_member"}\n');refuse(lambda:app.execute('preview_thermal_history',dict(path='mapping.json')),'duplicate JSON key')
 (ws/'mapping.json').write_bytes(baseline_raw.replace(b'"load_factor":1',b'"load_factor":NaN'));refuse(lambda:app.execute('preview_thermal_history',dict(path='mapping.json')),'nonfinite JSON')
 # Native observation validator must reject corrupted energy data even with pinned new SHA.
 corrupt=decode(multi,THERMAL_LIMIT);corrupt['payload']['trace']['samples'][1][len(corrupt['payload']['trace']['spatial']['cells'])]='0x0p+0';bad=copy.deepcopy(baseline_q);bad['request_id']='refused';bind(m,corrupt,bad);refuse(lambda:app.execute('run_thermal_history',dict(path='mapping.json')),'corrupt native observation')
 bind(m,multi,baseline_q)
 # Native replay accepts strtod decimal strings; the consumer must not interpret
 # these with Python fromhex, which assigns a different physical temperature.
 low=decode((ROOT/'examples/thermal_history_scenario.json').read_bytes());low['layers'][0].update(cells=1,min_k=0,max_k=10,initial_k=1.2);low['ends'][0]['kind']=low['ends'][1]['kind']=0
 for phase in low['power_schedule']:phase['power_w']=[0]
 owner=ThermalValidator(a.thermal_native)
 try:
  owner.call('inspect',{});owner.call('replace',dict(scenario=low));owner.call('step',dict(steps=60));lowpath=ws/'low.json';owner.call('result_export',dict(path=str(lowpath)))
  raw=lowpath.read_bytes();token=decode(raw,THERMAL_LIMIT)['payload']['trace']['samples'][0][0];decimal=repr(float.fromhex(token));raw=raw.replace(('"'+token+'"').encode(),('"'+decimal+'"').encode());check(decode(raw,THERMAL_LIMIT)['payload']['trace']['samples'][0][0]==decimal,'decimal fixture actually replaced native hex');payload=json.dumps(decode(raw,THERMAL_LIMIT)['payload'],separators=(',',':'),ensure_ascii=False).encode();h=14695981039346656037
  for byte in payload:h=((h^byte)*1099511628211)&((1<<64)-1)
  raw=raw.rsplit(b',"checksum_fnv1a64":',1)[0]+b',"checksum_fnv1a64":"'+f'{h:016x}'.encode()+b'"}';lowpath.write_bytes(raw)
  owner.call('result_replay',dict(path=str(lowpath)));check(True,'native decimal observation replay actually accepts')
 finally:owner.close()
 bad=copy.deepcopy(spec);bad.update(request_id='decimal',samples=[0]);bad['layers'][0]['stress_free_temperature_k']=1;bind(original_model,raw,bad)
 refuse(lambda:app.execute('run_thermal_history',dict(path='mapping.json')),'decimal-vs-hex temperature ambiguity');check(not (ws/'thermal_runs/decimal').exists(),'ambiguous numeric encoding publishes nothing')
 bind(m,multi,baseline_q)
 # Malformed top-level source values must refuse without killing an MCP session.
 for malformed in ([],None):
  raw=encode(malformed);(ws/'temperature-history.json').write_bytes(raw);bad=copy.deepcopy(baseline_q);bad.update(request_id='malformed',result_sha256=digest(raw));write('mapping.json',bad)
  refuse(lambda:app.execute('run_thermal_history',dict(path='mapping.json')),'malformed result envelope '+str(malformed))
 calls=messages[:3]+[dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='run_thermal_history',arguments=dict(path='mapping.json'))),dict(jsonrpc='2.0',id=4,method='tools/call',params=dict(name='read_thermal_history',arguments=dict(request_id='slender-cycle')))]
 proc=subprocess.run(cli+['mcp-stdio'],input=b''.join(encode(x) for x in calls),capture_output=True,check=True);out=[decode(x,32*1024*1024) for x in proc.stdout.splitlines()];check(out[-2]['result']['isError'] is True,'MCP malformed envelope refusal');check(out[-1]['result']['structuredContent']==free,'MCP continuation after malformed envelope');cases.append('persistent MCP continues after malformed thermal source')
 bind(m,multi,baseline_q)
 # Missing owner is a clear configuration refusal, not a bypass of native validation.
 refuse(lambda:Workbench(ws,a.binary).execute('preview_thermal_history',dict(path='mapping.json')),'missing thermal validator')
 app.cancelled=lambda:True;refuse(lambda:app.execute('run_thermal_history',dict(path='mapping.json')),'cancel before static sample');app.cancelled=lambda:False
 count=[0]
 def cancel_later():
  count[0]+=1;return count[0]>1
 fresh=copy.deepcopy(baseline_q);fresh['request_id']='cancel-later';bind(m,multi,fresh);app.cancelled=cancel_later
 refuse(lambda:app.execute('run_thermal_history',dict(path='mapping.json')),'cancel after one staged equilibrium');check(not (ws/'thermal_runs/cancel-later').exists(),'mid-study cancellation publishes nothing');app.cancelled=lambda:False
 # A late numerical refusal leaves no newly completed study (unrestrained template).
 badm=copy.deepcopy(m);badm['supports']=[];bad=copy.deepcopy(baseline_q);bad['request_id']='unstable';bind(badm,s=bad);refuse(lambda:app.execute('run_thermal_history',dict(path='mapping.json')),'unstable numerical candidate');check(not (ws/'thermal_runs/unstable').exists(),'numerical refusal publishes no study')
 bind(m,multi,baseline_q)
 # Same ID with different accepted input cannot overwrite an existing study.
 bad=copy.deepcopy(baseline_q);bad['samples']=[0];bind(s=bad);refuse(lambda:app.execute('run_thermal_history',dict(path='mapping.json')),'request identity conflict');check(app.execute('read_thermal_history',dict(request_id='multi'))==result,'accepted study survives conflict/refusals')
 # File mutation is detectable by the independent reader.
 saved=ws/'thermal_runs/multi/sample-0.json';original=saved.read_bytes();saved.write_bytes(original+b' ');refuse(lambda:app.execute('read_thermal_history',dict(request_id='multi')),'frozen result corruption');saved.write_bytes(original)
 ready=ws/'thermal_runs/multi/READY';seal=ready.read_bytes();ready.unlink();refuse(lambda:app.execute('read_thermal_history',dict(request_id='multi')),'unsealed partial publication');ready.write_bytes(seal)
 # Interrupted publication of exact artifacts can finish under the same identity.
 bind(m,multi,baseline_q);ready.unlink();check(app.execute('run_thermal_history',dict(path='mapping.json'))==result,'exact interrupted publication recovery');cases.append('same-identity interrupted publication completion')
 check(app.execute('read_thermal_history',dict(request_id='slender-cycle'))==free,'first accepted study remains intact')
report=dict(status='pass',cases=len(cases),checks=checks,case_names=cases,relative_tolerance=1e-9,independent_reference='integrated axial eigenstrain and compliance; bar and spring equilibrium',transport='actual CLI/agent/MCP/local worker; independent frozen reader',physical_time_advance=False)
a.output.write_bytes(encode(report));print('PASS thermal history',len(cases),'cases',checks,'checks')
