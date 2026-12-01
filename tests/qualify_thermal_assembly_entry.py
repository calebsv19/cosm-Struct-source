"""CP4.1–3 real native source admission, exact-time joins and connected topology."""
import argparse, copy, json, subprocess, sys
from pathlib import Path
from unittest.mock import patch
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT/'tools'))
from ss4.contracts import encode, decode, digest, Refusal, MAX_RESULT
from ss4.dispatch import Workbench
from ss4.native import NativeSession
from ss9.examples import create
from ss9.thermal_source import ThermalValidator, THERMAL_LIMIT
from ss9.assembly_contract import SCHEMA, specification
from ss9.assembly_time import join
from ss9.assembly_topology import generated
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--scratch',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
a.scratch.mkdir(); ws=a.scratch/'workspace';ws.mkdir();legacy=create(ws,a.thermal_native);checks=0;cases=[]
def check(v,why):
 global checks
 checks+=1;assert v,why

def refuse(fn,why):
 try:fn()
 except Refusal:check(True,why)
 else:raise AssertionError('Expected refusal: '+why)
 cases.append(why)

def write(path,x):
 raw=x if isinstance(x,bytes) else encode(x);(ws/path).write_bytes(raw);return raw
scenario=decode((ROOT/'examples/thermal_history_scenario.json').read_bytes());scenario['step_num']=5;scenario['steps']=120
for row in scenario['power_schedule']:row['end_step']*=2
owner=ThermalValidator(a.thermal_native)
try:
 owner.call('inspect',{});owner.call('replace',dict(scenario=scenario));owner.call('step',dict(steps=60));owner.call('step',dict(steps=60));owner.call('result_export',dict(path=str(ws/'second.json')))
finally:owner.close()
traces={};sources=[]
for id_,path in [('hot','temperature-history.json'),('cool','second.json')]:
 data=(ws/path).read_bytes();trace=decode(data,THERMAL_LIMIT)['payload']['trace'];traces[id_]=trace
 sources.append(dict(id=id_,result_path=path,result_sha256=digest(data),engine=trace['engine'],scenario_digest_fnv1a64=trace['scenario_digest_fnv1a64'],assembly_id=trace['spatial']['assembly_id'],axis='along_member',cells=trace['spatial']['cells']))
model=decode((ws/'template.json').read_bytes());beam=model['members'][0];model['nodes'] += [dict(id='c',xyz_m=[1,0,1]),dict(id='d',xyz_m=[1,1,0])];model['members'] += [dict(beam,id='column',node_a='b',node_b='c'),dict(beam,id='brace',node_a='b',node_b='d',local_y_hint=[0,0,1])];model['loads']=[dict(id='weight',target='c',kind=0,local=0,values=[0,0,-1,0,0,0])]
model_raw=write('assembly-model.json',model)
layer=legacy['layers']
spec=dict(schema=SCHEMA,request_id='assembly-entry',model_path='assembly-model.json',model_sha256=digest(model_raw),sources=sources,members=[dict(member='beam',mode='mapped',source='hot',direction='forward',layers=layer),dict(member='column',mode='mapped',source='cool',direction='reverse',layers=layer),dict(member='brace',mode='mechanical_only')],times=[dict(time_num=t,time_den=1) for t in [0,200,400,600]],load_factor=1)
write('assembly.json',spec);app=Workbench(ws,a.binary,a.thermal_native)
original={p.name:digest(p.read_bytes()) for p in ws.iterdir() if p.is_file()};calls=[];native_call=NativeSession.call

def validation_only(self,command,args):
 calls.append(command);assert command=='spatial_validate','Assembly preparation must never solve';return native_call(self,command,args)
with patch.object(NativeSession,'call',validation_only):result=app.execute('preview_thermal_history',dict(path='assembly.json'))
check(calls==['spatial_validate','spatial_validate'],'validate authored/derived only')
check(result['execution_available'] is True and not result['numerical_admission'] and not result['physical_time_advance'],'preparation-only scope')
check(len(result['model']['members'])==9 and len(result['model']['nodes'])==10,'eight mapped segments plus unheated branch')
check(result['model']['supports']==model['supports'] and result['model']['loads']==model['loads'],'preserve supports/nodal loads')
check(result['model']['members'][-1]==model['members'][-1],'preserve unheated member')
check(result['member_classification'][-1]['thermal_fields_available'] is False,'no fake thermal cells')
check(result['times'][1]['sources'][0]['sample']==20 and result['times'][1]['sources'][1]['sample']==40,'different indices same time')
check(result['mapping'][4]['source_cell_index']==3 and result['mapping'][4]['begin_m']==0,'reverse source coordinate association')
check(result['mapping'][4]['node_a']=='b' and result['mapping'][-1]['node_b']=='c','authored endpoint orientation retained')
check(len({r['cell_id'] for r in result['mapping']})==8,'source cell IDs namespaced across members')
check(not list(ws.glob('.thermal-assembly-preview-*')) and not (ws/'thermal_runs').exists(),'preview leaves no staging or study')
check(all(digest((ws/n).read_bytes())==h for n,h in original.items()),'input sources unchanged')
app.cancelled=lambda:True
refuse(lambda:app.execute('run_thermal_history',dict(path='assembly.json')),'cancel before assembly execution')
app.cancelled=lambda:False
check(not (ws/'thermal_runs').exists(),'execution guard has no publication')
# Preparation graph stable under source-list and classification-list reordering.
q=copy.deepcopy(spec);q['sources'].reverse();q['members'].reverse();write('reorder.json',q)
other=app.execute('preview_thermal_history',dict(path='reorder.json'));check(other['model']==result['model'] and other['mapping']==result['mapping'],'stable generated topology under declaration reorder')
# Explicit reuse maps one admitted source to two targets without duplicate aliases.
q=copy.deepcopy(spec);q['sources']=q['sources'][:1];q['members'][1]['source']='hot';write('reuse.json',q)
r=app.execute('preview_thermal_history',dict(path='reuse.json'));check(len(r['sources'])==1 and len(r['mapping'])==8,'explicit source reuse')
# Direct exact-time tests use native-validated exported traces.
q=copy.deepcopy(spec);q['times']=[dict(time_num=5,time_den=1)];refuse(lambda:join(q,traces),'time absent from first source')
q=copy.deepcopy(spec);q['times']=[dict(time_num=201,time_den=1)];refuse(lambda:join(q,traces),'same index cannot substitute physical time')
for label,mutate in [
 ('boolean time',lambda q:q['times'][0].update(time_num=True)),('unreduced time',lambda q:q['times'][0].update(time_den=2)),
 ('duplicate times',lambda q:q['times'].append(q['times'][0])),('time order',lambda q:q['times'].reverse()),
 ('source aliases',lambda q:q['sources'][1].update(result_sha256=q['sources'][0]['result_sha256'])),
 ('source ID duplicate',lambda q:q['sources'][1].update(id='hot')),('source bound',lambda q:q.update(sources=q['sources']*5)),
 ('member duplicate',lambda q:q['members'].append(q['members'][0])),('missing classification',lambda q:q['members'].pop()),
 ('unknown source',lambda q:q['members'][0].update(source='absent')),('direction missing',lambda q:q['members'][0].pop('direction')),
 ('invalid Tref',lambda q:q['members'][0]['layers'][0].update(stress_free_temperature_k=-1)),
 ('source hash changed',lambda q:q['sources'][0].update(result_sha256='0'*64)),
 ('cell provenance changed',lambda q:q['sources'][0]['cells'][0].update(begin_m=.01)),
 ('unsupported schema',lambda q:q.update(schema='future')),('unknown field',lambda q:q.update(extra=True))]:
 q=copy.deepcopy(spec);mutate(q);write('bad.json',q)
 refuse(lambda:app.execute('preview_thermal_history',dict(path='bad.json')),label)
# Geometry-specific failures are native or adapter refusals; all preserve source and no run.
for label,mutate in [
 ('release',lambda m:m['members'][0].update(release_a=1)),('wrong length',lambda m:m['nodes'][1].update(xyz_m=[2,0,0])),
 ('unused node',lambda m:m['nodes'].append(dict(id='unused',xyz_m=[4,4,4]))),
 ('non-nodal load',lambda m:m['loads'][0].update(kind=1,target='beam')),
 ('coincident distinct disconnected nodes',lambda m:(m['nodes'].append(dict(id='b2',xyz_m=[1,0,0])),m['members'][1].update(node_a='b2'))),
 ('generated node collision',lambda m:m['nodes'][-1].update(id=generated('n','hot','beam',1))),
 ('generated member collision',lambda m:m['members'][-1].update(id=generated('m','hot','beam',0)))]:
 m=copy.deepcopy(model);mutate(m);q=copy.deepcopy(spec);q['model_sha256']=digest(write('bad-model.json',m));q['model_path']='bad-model.json';write('bad.json',q)
 refuse(lambda:app.execute('preview_thermal_history',dict(path='bad.json')),label)
# Additional ordinary topologies use the actual validated observation sources.
for name,tip in [('line',[2,0,0]),('corner',[1,0,1])]:
 m=copy.deepcopy(model);m['nodes']=m['nodes'][:3];m['nodes'][2]['xyz_m']=tip;m['members']=m['members'][:2]
 q=copy.deepcopy(spec);q['members']=q['members'][:2];q['model_path']=name+'.json';q['model_sha256']=digest(write(q['model_path'],m));write('variant.json',q)
 rr=app.execute('preview_thermal_history',dict(path='variant.json'));check(len(rr['model']['members'])==8,name+' mapped topology');check(rr['mapping'][3]['node_b']=='b' and rr['mapping'][4]['node_a']=='b',name+' shared joint retained')
m=copy.deepcopy(model);m['nodes']=[dict(id='n'+str(i),xyz_m=[i,0,0]) for i in range(9)];m['members']=[dict(beam,id='m'+str(i),node_a='n'+str(i),node_b='n'+str(i+1)) for i in range(8)];m['supports']=[dict(id='root',node='n0',dof_mask=63)];m['loads']=[]
q=copy.deepcopy(spec);q['sources']=q['sources'][:1];q['members']=[dict(member='m'+str(i),mode='mapped',source='hot',direction='forward',layers=layer) for i in range(8)];q['model_path']='eight.json';q['model_sha256']=digest(write('eight.json',m));write('variant.json',q)
rr=app.execute('preview_thermal_history',dict(path='variant.json'));check(len(rr['model']['members'])==32 and len(rr['member_classification'])==8,'eight authored member successful admission')
# Independent unit refusal at combined capacity; source validity is not claimed here.
from ss9.assembly_topology import derive
m['members'].append(dict(beam,id='m8',node_a='n8',node_b='n9'));m['nodes'].append(dict(id='n9',xyz_m=[9,0,0]));q['members'].append(dict(member='m8',mode='mapped',source='hot',direction='forward',layers=layer))
refuse(lambda:specification(q),'nine authored member cap')
write('scalar.json',[]);refuse(lambda:app.execute('preview_thermal_history',dict(path='scalar.json')),'nonobject preview mapping');refuse(lambda:app.execute('run_thermal_history',dict(path='scalar.json')),'nonobject run mapping')
# Native source validation succeeds before mutation; final input readback catches drift.
from ss9 import assembly_preview
validate_original=assembly_preview.validate
original_source=(ws/'temperature-history.json').read_bytes()
def changed_source(*args):
 out=validate_original(*args)
 (ws/'temperature-history.json').write_bytes(original_source+b' ')
 return out
try:
 with patch.object(assembly_preview,'validate',changed_source):refuse(lambda:app.execute('preview_thermal_history',dict(path='assembly.json')),'source drift after native validation')
finally:(ws/'temperature-history.json').write_bytes(original_source)

# Isolated adapter tests reach the actual collision guard (not earlier unknown-node checks).
from ss9.assembly_topology import derive
for kind in ['member','node']:
 m=copy.deepcopy(model);q=copy.deepcopy(spec)
 if kind=='member':
  collision=generated('m','hot','beam',0);m['members'][-1]['id']=collision;q['members'][-1]['member']=collision
 else:
  collision=generated('n','hot','beam',1);m['nodes'][-1]['id']=collision;m['members'][-1]['node_b']=collision
 try:derive(m,traces,q)
 except Refusal as error:check('Generated '+kind+' ID collision' in error.message,'actual '+kind+' collision guard')
 else:raise AssertionError('collision accepted')
# Reduced fractional times join by rational value without float rounding.
unit_traces=copy.deepcopy(traces);unit_traces['hot']['scenario'].update(step_num=1,step_den=3);unit_traces['cool']['scenario'].update(step_num=1,step_den=6)
q=copy.deepcopy(spec);q['times']=[dict(time_num=1,time_den=3)];joined=join(q,unit_traces);check([x['sample'] for x in joined[0]['sources']]==[1,2],'exact fractional-time unit join')

# Exercise actual CLI, agent and MCP against the same dispatcher.
base=[sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(ws),'--native',str(a.binary),'--thermal-native',str(a.thermal_native)]
check(decode(subprocess.check_output(base+['preview_thermal_history','--arguments','{"path":"assembly.json"}']),MAX_RESULT)==result,'CLI parity')
reply=decode(subprocess.check_output(base+['agent-stdio'],input=encode(dict(id=1,command='preview_thermal_history',arguments=dict(path='assembly.json')))),MAX_RESULT);check(reply['ok'] and reply['result']==result,'agent parity')
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='cp4-entry',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized',params={}),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='preview_thermal_history',arguments=dict(path='assembly.json')))]
replies=[decode(x,MAX_RESULT) for x in subprocess.check_output(base+['mcp-stdio'],input=b''.join(encode(x) for x in messages)).splitlines()];check(replies[-1]['result']['structuredContent']==result,'MCP parity')
# Old single-member path still prepares independently under its original schema.
legacy_preview=app.execute('preview_thermal_history',dict(path='mapping.json'));check(legacy_preview['schema']=='structural_sim_thermal_preview_v1','legacy preview preserved')
check(not (ws/'thermal_runs').exists() and not list(ws.glob('.thermal-assembly-preview-*')),'all refusals leave no persistent study')
a.output.write_bytes(encode(dict(status='passed',checks=checks,refusal_cases=cases,native_commands=calls,source_count=2,derived_members=9,scope='CP4.1–3 preparation only; no assembled equilibrium',preview_sha256=digest(encode(result)))))
(a.output.parent/'assembly-preview.json').write_bytes(encode(result));print('CP4.1–3 assembly preparation PASS',checks,'checks')
