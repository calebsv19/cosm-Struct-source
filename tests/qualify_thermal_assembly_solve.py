"""CP4.4–6 independent physical response, durability and real transport proof."""
import argparse,copy,sys,subprocess,json,shutil,math,signal
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,decode,digest,Refusal,MAX_RESULT
from ss4.dispatch import Workbench
from ss4.native import NativeSession
from ss4.storage import Workspace
from ss9.assembly_cases import cases,physical_result
from ss9 import assembly_engine,assembly_reader
from thermal_frame_reference import solve as reference
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--scratch',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--fixtures',type=Path,required=True);a=p.parse_args();a.scratch.mkdir();ws=a.scratch/'workspace';shutil.copytree(a.fixtures,ws)
app=Workbench(ws,a.binary,a.thermal_native);checks=0;scenarios=[];errors={k:0 for k in ['displacement','rotation','force','moment','energy','stress']}
# Frozen BEFORE comparisons. Small absolute floors handle zero-load/free-expansion values.
TOL={'displacement':(2e-11,2e-7),'rotation':(2e-11,2e-7),'force':(2e-5,2e-7),'moment':(2e-6,2e-7),'energy':(2e-9,2e-7),'stress':(2e-2,2e-7)}
def check(v,why):
 global checks
 checks+=1;assert v,why

def close(x,y,kind):
 absolute,relative=TOL[kind];scale=absolute+relative*max(abs(x),abs(y));errors[kind]=max(errors[kind],abs(x-y)/scale);check(abs(x-y)<=scale,f'{kind} {x} vs {y}')
def refusal(fn,why,status=None):
 try:fn()
 except Refusal as e:check(status is None or e.status==status,why+': '+e.status)
 else:raise AssertionError('Expected refusal '+why)
def write(path,x):
 raw=x if isinstance(x,bytes) else encode(x);(ws/path).write_bytes(raw);return raw
original=decode((ws/'assembly.json').read_bytes());template=decode((ws/'assembly-model.json').read_bytes());beam=template['members'][0]
base_layers=original['members'][0]['layers'];all_runs=[]
def run_case(name,points,members,supports,heated,load=None,alpha=12e-6,neutral=False,reverse=False):
 model=copy.deepcopy(template);model['nodes']=[dict(id=k,xyz_m=v) for k,v in points.items()];model['members']=[dict(beam,id=k,node_a=u,node_b=v) for k,u,v in members];model['supports']=[dict(id='s'+str(i),node=n,dof_mask=mask) for i,(n,mask) in enumerate(supports)];model['loads']=load or []
 spec=copy.deepcopy(original);spec['request_id']=name;spec['sources']=spec['sources'][:1];spec['times']=[dict(time_num=0 if neutral else 400,time_den=1)];spec['model_path']=name+'-model.json';spec['model_sha256']=digest(write(spec['model_path'],model));spec['members']=[]
 for m in model['members']:
  if m['id'] in heated:
   layers=copy.deepcopy(base_layers)
   for layer in layers:layer['expansion_per_k']=alpha
   spec['members'].append(dict(member=m['id'],mode='mapped',source='hot',direction='reverse' if reverse else 'forward',layers=layers))
  else:spec['members'].append(dict(member=m['id'],mode='mechanical_only'))
 path=name+'.json';write(path,spec);result=app.execute('run_thermal_history',dict(path=path));check(result['status']=='completed',name)
 frozen=ws/result['model_path'];derived=decode(frozen.read_bytes());case=result['receipt']['cases'][0];thermal=decode((frozen.parent/case['thermal_path']).read_bytes());snapshot=result['snapshots'][0];r=snapshot['result'];ref=reference(derived,thermal,spec['load_factor'])
 for row in r['nodes']:
  expected=ref['nodes'][row['id']]
  for i,j,sign,kind in [(0,0,1,'displacement'),(2,1,1,'displacement'),(4,2,-1,'rotation')]:close(row['displacement'][i],sign*expected['u'][j],kind)
  for i,j,sign,kind in [(0,0,1,'force'),(2,1,1,'force'),(4,2,-1,'moment')]:close(row['reaction'][i],sign*expected['reaction'][j],kind)
 for row in r['members']:
  q=ref['forces'][row['id']]
  for i,j,sign,kind in [(0,0,1,'force'),(2,1,1,'force'),(4,2,-1,'moment'),(6,3,1,'force'),(8,4,1,'force'),(10,5,-1,'moment')]:close(row['end_forces'][i],sign*q[j],kind)
  member=next(m for m in derived['members'] if m['id']==row['id']);sec=next(s for s in derived['sections'] if s['id']==member['section']);axial=q[3]/sec['area_m2'];bend=max(abs(q[2]),abs(q[5]))*sec['extreme_z_m']/sec['iy_m4']
  close(row['maximum_tension_pa'],max(0,axial+bend),'stress');close(row['maximum_compression_pa'],max(0,-axial+bend),'stress')
  if row['id'] in snapshot['mechanical_only_members']:check('temperature_k' not in row and row['thermal_strain']==0,'no physical neutral temperature')
 close(r['strain_energy_j'],ref['energy'],'energy')
 for v in r['force_balance_n']:close(v,0,'force')
 for v in r['moment_balance_nm']:close(v,0,'moment')
 with NativeSession(a.binary,ws) as native:
  direct=native.call('spatial_solve',dict(path=str(frozen),thermal_path=str(frozen.parent/case['thermal_path']),load_factor=spec['load_factor']))
  check(encode(physical_result(direct,snapshot['mechanical_only_members']))==encode(r),'direct-native assembled parity')
  if neutral:
   bare=native.call('spatial_solve',dict(path=str(frozen),load_factor=spec['load_factor']))
   for x,y in zip(r['nodes'],bare['nodes']):
    for i in range(6):close(x['displacement'][i],y['displacement'][i],'displacement')
 check(app.execute('run_thermal_history',dict(path=path))==result,'exact sealed run reuse')
 scenarios.append(name);all_runs.append(result);return result,spec
line={'a':[0,0,0],'b':[1,0,0],'c':[2,0,0]};serial=[('first','a','b'),('second','b','c')]
free,spec=run_case('serial-free',line,serial,[('a',63)],{'first','second'})
# Independent integrated expansion/compliance closed form for the line.
for name,supports in [('serial-fixed',[('a',63),('c',63)])]:fixed,_=run_case(name,line,serial,supports,{'first','second'})
load=[dict(id='tip',target='c',kind=0,local=0,values=[3,0,-.2,0,0,0])]
neutral,_=run_case('neutral-mechanical',line,serial,[('a',63)],{'first'},load,neutral=True)
unequal,_=run_case('heated-cooler-line',line,serial,[('a',63),('c',63)],{'first'})
corner={'a':[0,0,0],'b':[1,0,0],'c':[1,0,1]}
run_case('corner-heated',corner,serial,[('a',63),('c',63)],{'first'},load)
portal={'a':[0,0,0],'b':[0,0,1],'c':[1,0,1],'d':[1,0,0]};portal_members=[('left','a','b'),('beam','b','c'),('right','c','d')]
portal_result,_=run_case('portal-heated',portal,portal_members,[('a',63),('d',63)],{'beam'},load)
check(any(abs(m['end_forces'][4])+abs(m['end_forces'][10])>1e-5 for m in portal_result['snapshots'][0]['result']['members']),'restrained frame develops bending')
rot={'a':[0,0,0],'b':[.6,0,.8],'c':[1.2,0,1.6]};run_case('rotated-line',rot,serial,[('a',63)],{'first','second'},load)
run_case('reverse-mapping',line,serial,[('a',63),('c',63)],{'first'},reverse=True)
run_case('negative-alpha',line,serial,[('a',63)],{'first'},alpha=-12e-6)
# Closed-form total free elongation and fixed axial force independent of matrix assembly.
def axial_closed(result,restrained):
 folder=ws/result['model_path'];m=decode(folder.read_bytes());c=result['receipt']['cases'][0];t=decode((folder.parent/c['thermal_path']).read_bytes());rows={x['member']:x for x in t['members']};ns={x['id']:x['xyz_m'] for x in m['nodes']};ms={x['id']:x for x in m['materials']};ss={x['id']:x for x in m['sections']};D=C=0
 for member in m['members']:
  row=rows[member['id']];L=sum((b-a)**2 for a,b in zip(ns[member['node_a']],ns[member['node_b']]))**.5;D+=L*row['expansion_per_k']*(row['temperature_k']-row['stress_free_temperature_k']);C+=L/(ms[member['material']]['youngs_modulus_pa']*ss[member['section']]['area_m2'])
 r=result['snapshots'][0]['result'];tip=next(n for n in r['nodes'] if n['id']=='c');close(tip['displacement'][0],0 if restrained else D,'displacement')
 for member in r['members']:close(member['end_forces'][6],-D/C if restrained else 0,'force')
axial_closed(free,False);axial_closed(fixed,True)
# Embed the independently qualified planar portal in a rotated spatial plane.
c,s=math.cos(.47),math.sin(.47)
def rotate(v):return [c*v[0]-s*v[1],s*v[0]+c*v[1],v[2]]
m=decode((ws/'portal-heated-model.json').read_bytes())
for node in m['nodes']:node['xyz_m']=rotate(node['xyz_m'])
for member in m['members']:member['local_y_hint']=rotate(member['local_y_hint'])
for l in m['loads']:l['values']=rotate(l['values'][:3])+rotate(l['values'][3:])
q=decode((ws/'portal-heated.json').read_bytes());q['request_id']='spatial-portal';q['model_path']='spatial-portal-model.json';q['model_sha256']=digest(write(q['model_path'],m));write('spatial-portal.json',q)
rotated=app.execute('run_thermal_history',dict(path='spatial-portal.json'));nodes={n['id']:n for n in portal_result['snapshots'][0]['result']['nodes']}
for node in rotated['snapshots'][0]['result']['nodes']:
 old=nodes[node['id']]
 for key,kind in [('displacement','displacement'),('reaction','force')]:
  expected=rotate(old[key][:3])+rotate(old[key][3:])
  for i,(x,y) in enumerate(zip(node[key],expected)):close(x,y,('rotation' if key=='displacement' else 'moment') if i>=3 else kind)
close(rotated['snapshots'][0]['result']['strain_energy_j'],portal_result['snapshots'][0]['result']['strain_energy_j'],'energy');scenarios.append('rotated spatial portal invariance')

# Real distinct sources and all four exact retained times from the CP4.1 fixture.
write('assembly.json',original);multi=app.execute('run_thermal_history',dict(path='assembly.json'));check(len(multi['snapshots'])==4,'multi-source case sequence');check(multi['snapshots'][1]['sources'][1]['sample']==40,'source-local time identity')
# Structural refinement at FIXED prescribed field, not a new Thermal discretization.
folder=ws/portal_result['model_path'];coarse=decode(folder.read_bytes());entry=portal_result['receipt']['cases'][0];thermal=decode((folder.parent/entry['thermal_path']).read_bytes());rows={x['member']:x for x in thermal['members']};refined=copy.deepcopy(coarse);refined['members']=[];temperatures=[];nodes={x['id']:x['xyz_m'] for x in coarse['nodes']}
for i,m in enumerate(coarse['members']):
 node='refine-'+str(i);refined['nodes'].append(dict(id=node,xyz_m=[(a+b)/2 for a,b in zip(nodes[m['node_a']],nodes[m['node_b']])]))
 for j,(u,v) in enumerate([(m['node_a'],node),(node,m['node_b'])]):
  id_='sub-'+str(i)+'-'+str(j);refined['members'].append(dict(m,id=id_,node_a=u,node_b=v));temperatures.append(dict(rows[m['id']],member=id_))
write('refined-model.json',refined);write('refined-temperature.json',dict(schema=thermal['schema'],members=temperatures))
with NativeSession(a.binary,ws) as native:rr=native.call('spatial_solve',dict(path='refined-model.json',thermal_path='refined-temperature.json',load_factor=1))
coarse_nodes={x['id']:x for x in portal_result['snapshots'][0]['result']['nodes']}
for row in rr['nodes']:
 if row['id'] in coarse_nodes:
  for i in range(6):close(row['displacement'][i],coarse_nodes[row['id']]['displacement'][i],'rotation' if i>=3 else 'displacement')
close(rr['strain_energy_j'],portal_result['snapshots'][0]['result']['strain_energy_j'],'energy');scenarios.append('fixed-field structural subdivision')

# Actual native-independent readback and CLI/agent/MCP/local-worker continuation.
base=[sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(ws),'--native',str(a.binary),'--thermal-native',str(a.thermal_native)]
check(decode(subprocess.check_output(base+['run_thermal_history','--arguments','{"path":"assembly.json"}']),MAX_RESULT)==multi,'CLI run parity')
check(decode(subprocess.check_output(base+['agent-stdio'],input=encode(dict(id=1,command='run_thermal_history',arguments=dict(path='assembly.json')))),MAX_RESULT)['result']==multi,'agent run parity')
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='cp4-solve',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_thermal_history',arguments=dict(path='assembly.json')))]
replies=[decode(x,MAX_RESULT) for x in subprocess.check_output(base+['mcp-stdio'],input=b''.join(encode(x) for x in messages)).splitlines()];check(replies[-1]['result']['structuredContent']==multi,'MCP run parity')
worker=[sys.executable,'-B',str(ROOT/'tools/structural_worker.py'),'--workspace',str(ws),'--native',str(a.binary),'--thermal-native',str(a.thermal_native),'--thermal-history','assembly.json'];check(decode(subprocess.check_output(worker),MAX_RESULT)==multi,'actual local worker reuse')
check(decode(subprocess.check_output([sys.executable,'-B',str(ROOT/'tools/structural_reader.py'),'--workspace',str(ws),'--thermal-history',original['request_id']]),MAX_RESULT)==multi,'solver-free separate reader')
# Cancellation, late failure, source drift, publication interruption and corruption.
def request(name):
 q=copy.deepcopy(original);q['request_id']=name;write(name+'.json',q);return name+'.json'
app.cancelled=lambda:True;refusal(lambda:app.execute('run_thermal_history',dict(path=request('cancel-early'))),'early cancellation','cancelled');app.cancelled=lambda:False
# Cancellation after the first thermal validator returns stops before the next source.
from ss9 import assembly_preview
source_validate=assembly_preview.validate;cancel=False;validated=0
def cancel_source(*args):
 global cancel,validated
 out=source_validate(*args);cancel=True;validated+=1;return out
app.cancelled=lambda:cancel
with patch.object(assembly_preview,'validate',cancel_source):refusal(lambda:app.execute('run_thermal_history',dict(path=request('cancel-source'))),'between-source cancellation','cancelled')
app.cancelled=lambda:False;check(validated==1 and not (ws/'thermal_runs/cancel-source').exists(),'one source only; no accepted candidate')
# Real local worker SIGTERM uses the same cooperative cancellation callback.
worker_path=request('worker-cancel');proc=subprocess.Popen([sys.executable,'-B',str(ROOT/'tools/structural_worker.py'),'--workspace',str(ws),'--native',str(a.binary),'--thermal-native',str(a.thermal_native),'--thermal-history',worker_path,'--announce-ready'],stdout=subprocess.PIPE,stderr=subprocess.PIPE)
check(decode(proc.stdout.readline())['worker_ready'],'worker readiness');proc.send_signal(signal.SIGTERM);stdout,stderr=proc.communicate(timeout=40);check(proc.returncode==2 and decode(stderr)['status']=='cancelled','actual worker cooperative cancellation');check(not (ws/'thermal_runs/worker-cancel').exists(),'worker cancellation no accepted candidate')

native_call=NativeSession.call;count=0
def late(self,cmd,args):
 global count
 out=native_call(self,cmd,args)
 if cmd=='spatial_solve':
  count+=1
  if count==2:raise Refusal('worker_failure','injected second-case failure')
 return out
with patch.object(NativeSession,'call',late):refusal(lambda:app.execute('run_thermal_history',dict(path=request('late-failure'))),'late failure rollback','worker_failure')
check(not (ws/'thermal_runs/late-failure').exists(),'late failure publishes nothing')
count=0
cancel=False
def cancel_case(self,cmd,args):
 global cancel
 out=native_call(self,cmd,args)
 if cmd=='spatial_solve':cancel=True
 return out
app.cancelled=lambda:cancel
with patch.object(NativeSession,'call',cancel_case):refusal(lambda:app.execute('run_thermal_history',dict(path=request('cancel-after-case'))),'post-native cancellation','cancelled')
app.cancelled=lambda:False;check(not (ws/'thermal_runs/cancel-after-case').exists(),'cancelled candidate absent')
ensure=Workspace.ensure;published=0
def interrupted(self,path,data):
 global published
 if path.startswith('thermal_runs/recover/'):
  published+=1
  if published==4:raise Refusal('worker_failure','injected publication interruption')
 return ensure(self,path,data)
recovery=request('recover')
with patch.object(Workspace,'ensure',interrupted):refusal(lambda:app.execute('run_thermal_history',dict(path=recovery)),'publication interruption')
check(not (ws/'thermal_runs/recover/READY').exists(),'partial publication not accepted');refusal(lambda:app.execute('read_thermal_history',dict(request_id='recover')),'partial reader refuses')
recovered=app.execute('run_thermal_history',dict(path=recovery));check(recovered['status']=='completed','same-request publication recovery')
q=copy.deepcopy(original);q['request_id']='recover';q['load_factor']=2;write('conflict.json',q);refusal(lambda:app.execute('run_thermal_history',dict(path='conflict.json')),'same ID changed request','conflict')
# Corrupt file is never accepted; restore original bytes without rewriting receipt.
p=ws/'thermal_runs/recover/map.json';saved=p.read_bytes();p.write_bytes(saved+b' ');refusal(lambda:app.execute('read_thermal_history',dict(request_id='recover')),'corrupt artifact','corrupt_result');p.write_bytes(saved)
# Source changes during solve are refused before any publication.
p=ws/'temperature-history.json';saved=p.read_bytes()
def drift(self,cmd,args):
 out=native_call(self,cmd,args)
 if cmd=='spatial_solve':p.write_bytes(saved+b' ')
 return out
try:
 with patch.object(NativeSession,'call',drift):refusal(lambda:app.execute('run_thermal_history',dict(path=request('source-drift'))),'source drift during cases','input_changed')
finally:p.write_bytes(saved)
check(not (ws/'thermal_runs/source-drift').exists(),'drift publishes nothing')
# A genuinely unsupported equilibrium refuses, independently of injected faults.
q=copy.deepcopy(original);q['request_id']='unsupported-rigid-body';q['model_path']='unsupported-model.json';m=copy.deepcopy(template);m['supports']=[];q['model_sha256']=digest(write(q['model_path'],m));write('unsupported.json',q)
refusal(lambda:app.execute('run_thermal_history',dict(path='unsupported.json')),'unsupported equilibrium');check(not (ws/'thermal_runs/unsupported-rigid-body').exists(),'numerical refusal publishes nothing')

# Independent readback needs only the sealed study: remove original mutable inputs.
frozen=ws/'thermal_runs'/original['request_id'];before={str(p.relative_to(frozen)):digest(p.read_bytes()) for p in frozen.rglob('*') if p.is_file()}
for name in ['assembly.json','assembly-model.json','temperature-history.json','second.json']:(ws/name).unlink()
check(assembly_reader.read(app.ws,original['request_id'])==multi,'readback independent of original inputs')
check(before=={str(p.relative_to(frozen)):digest(p.read_bytes()) for p in frozen.rglob('*') if p.is_file()},'accepted payload unchanged')
check(not list(ws.glob('.thermal-assembly-*')),'all staging retired')
a.output.write_bytes(encode(dict(status='passed',checks=checks,physical_cases=scenarios,tolerances=TOL,max_fraction_of_tolerance=errors,reference='independent planar3DOF/node Python assembly and pivoted elimination; no shared numerical calls',external_solver_run=False,transport='actual CLI/agent/MCP/local worker/separate reader',physical_time_advance=False)))
print('CP4.4–6 assembled solve/durability/reference PASS',checks)
