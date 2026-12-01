"""Solver-free reader and comparable scalar result summaries."""
import math
from .contracts import require,decode,digest,MAX_RESULT,identifier,encode,derive,study,closed,HASH

def summarize(result):
 profile=result['profile'] if 'profile' in result else 'frame_2d';rows=[]
 if result.get('schema')=='structural_sim_spatial_static_v1':
  for v in result['members']:rows.append(dict(kind='member',id=v['id'],displacement_m=v['chord_deflection_bound_m'],utilization=max(v['stress_utilization'],v['deflection_utilization'])))
  for v in result.get('panels',[]):rows.append(dict(kind='panel',id=v['id'],displacement_m=v['maximum_sampled_normal_displacement_m'],utilization=max(v['maximum_sampled_utilization'],v['deflection_utilization'])))
  limits=any(v['utilization']>1 for v in rows);energy=result['strain_energy_j']
 elif profile=='frame_2d':
  for v in result['members']:
   rows.append(dict(kind='member',id=v['id'],displacement_m=v['max_chord_deflection_m'],utilization=max(v['tension_utilization'],v['compression_utilization'],v['shear_utilization'],v['deflection_utilization'])))
  limits=result['diagnostics']['limits_exceeded'];energy=result['diagnostics']['strain_energy_j']
 else:
  for v in result['panels']:rows.append(dict(kind='panel',id=v['id'],displacement_m=v['max_relative_displacement_m'],utilization=max(v['max_utilization'],v['displacement_utilization'])))
  limits=result['limits_exceeded'];energy=result['strain_energy_j']
 for v in result.get('attachments',result.get('connections',[])):
  if 'utilization' in v:rows.append(dict(kind='connection',id=v['id'],displacement_m=0,utilization=max(v['utilization']) if isinstance(v['utilization'],list) else v['utilization']))
 require(all(math.isfinite(v['displacement_m']) and math.isfinite(v['utilization']) for v in rows),'Nonfinite governing quantities','corrupt_result')
 governing=max(rows,key=lambda v:v['utilization']) if rows else None
 return dict(profile=profile,max_displacement_m=max((v['displacement_m'] for v in rows),default=0),max_utilization=max((v['utilization'] for v in rows),default=0),governing=governing,limits_exceeded=limits,strain_energy_j=energy)

def accepted_request(ws,request_id):
 identifier(request_id);base=f'runs/{request_id}';receipt=decode(ws.read(base+'/receipt.json'))
 closed(receipt,('schema','request_id','request_sha256','native','host_sha256','cases'))
 require(receipt['schema']=='structural_sim_study_receipt_v1' and receipt['request_id']==request_id,'Wrong receipt identity','wrong_input')
 for key in ('request_sha256','host_sha256'):require(isinstance(receipt[key],str) and HASH.fullmatch(receipt[key]),'Invalid receipt digest','corrupt_result')
 closed(receipt['native'],('binary_sha256','core_version','program_version'))
 require(isinstance(receipt['native']['binary_sha256'],str) and HASH.fullmatch(receipt['native']['binary_sha256']),'Invalid native digest','corrupt_result')
 raw=ws.read(base+'/request.json');require(digest(raw)==receipt['request_sha256'],'Accepted request changed','wrong_input');request=study(decode(raw))
 require(request['request_id']==request_id and isinstance(receipt['cases'],list) and len(receipt['cases'])==len(request['cases']),'Wrong accepted case count','corrupt_result')
 for saved,recipe in zip(receipt['cases'],request['cases']):
  closed(saved,('id','source_sha256','model_sha256'))
  require(saved['id']==recipe['id'] and saved['source_sha256']==recipe['model_sha256'],'Accepted cases differ from recipes','wrong_input')
  require(isinstance(saved['model_sha256'],str) and HASH.fullmatch(saved['model_sha256']),'Invalid derived digest','corrupt_result')
 return receipt,request

def read_case(ws,request_id,case_id,receipt=None):
 identifier(request_id);identifier(case_id);base=f'runs/{request_id}'
 actual,request=accepted_request(ws,request_id)
 require(receipt is None or receipt==actual,'Wrong supplied receipt','wrong_input');receipt=actual
 require(case_id in [v['id'] for v in receipt['cases']],'Case not in accepted request','wrong_input')
 data=ws.read(base+'/cases/'+case_id+'.json',MAX_RESULT);record=decode(data,MAX_RESULT);require(record['schema']=='structural_sim_case_result_v1' and record['request_id']==request_id and record['case_id']==case_id,'Wrong result identity','wrong_input')
 expected=next(v for v in receipt['cases'] if v['id']==case_id)
 sealed={k:v for k,v in record.items() if k!='payload_sha256'};require(record['payload_sha256']==digest(encode(sealed)),'Case payload is corrupt','corrupt_result')
 require(record['model_sha256']==expected['model_sha256'] and record['native']==receipt['native'] and record['host_sha256']==receipt['host_sha256'],'Result provenance differs','wrong_input')
 origin=ws.read(base+'/origins/'+case_id+'.json');recipe=next(c for c in request['cases'] if c['id']==case_id)
 require(digest(origin)==recipe['model_sha256'] and digest(encode(derive(decode(origin),recipe)))==expected['model_sha256'],'Frozen model differs from accepted recipe','wrong_input')
 model=ws.read(base+'/inputs/'+case_id+'.json');require(digest(model)==expected['model_sha256'],'Frozen input changed','wrong_input')
 # Native input identity refers to exactly the frozen bytes fed to its codec.
 require(record['status'] in ('ok','failed'),'Invalid case outcome','corrupt_result')
 if record['status']=='ok':
  expected_profile=decode(model)['profile'];result_profile=record['result'].get('profile','frame_2d');spatial_profiles={'frame_3d':'spatial_frame_euler_bernoulli_v1','shell_3d':'spatial_shell_q4_mitc4_v1','assembly_3d':'spatial_mixed_frame_shell_v1'}
  require(result_profile==spatial_profiles.get(expected_profile,expected_profile),'Result profile differs from input','wrong_input')
  h=1469598103934665603 # legacy core_base fingerprint seed; SHA-256 is authoritative
  for b in model:h=((h^b)*1099511628211)&((1<<64)-1)
  require(record['result']['input_fingerprint_fnv1a64']==f'{h:016x}','Native result has wrong input','wrong_input')
  require(record['summary']==summarize(record['result']),'Summary does not match raw result','corrupt_result')
 return record,digest(data),len(data)

def read_run(ws,request_id):
 identifier(request_id);base=f'runs/{request_id}';receipt,request=accepted_request(ws,request_id)
 require(digest(ws.read(base+'/request.json'))==receipt['request_sha256'],'Accepted request bytes changed','wrong_input')
 completed=[];hashes={};total=0
 for case in receipt['cases']:
  path=ws.path(base+'/cases/'+case['id']+'.json')
  if not path.exists():break
  record,h,size=read_case(ws,request_id,case['id'],receipt);total+=size;require(total<=128*1024*1024,'Study output exceeds bound','capacity');hashes[case['id']]=h;completed.append(dict(id=case['id'],status=record['status'],summary=record.get('summary'),diagnostic=record.get('diagnostic')))
 present={p.name for p in ws.path(base+'/cases').iterdir() if p.is_file()}
 require(present=={v['id']+'.json' for v in completed},'Unexpected or noncontiguous case output','corrupt_result')
 status='interrupted';terminal=None
 if ws.path(base+'/READY').exists():
  raw=ws.read(base+'/manifest.json');require(ws.read(base+'/READY').decode().strip()==digest(raw),'Terminal manifest is corrupt','corrupt_result');terminal=decode(raw)
  validate_terminal(terminal,request_id,receipt,completed,hashes)
  status=terminal['status']
 return dict(schema='structural_sim_study_readback_v1',request_id=request_id,status=status,completed_cases=completed,total_cases=len(receipt['cases']),terminal=terminal)

def validate_terminal(terminal,request_id,receipt,completed,hashes):
 closed(terminal,('schema','request_id','request_sha256','status','case_sha256','completed_cases','total_cases','physical_time_advance','final_qualification'))
 require(terminal['request_id']==request_id and terminal['request_sha256']==receipt['request_sha256'] and terminal['case_sha256']==hashes,'Terminal identity/case integrity mismatch','corrupt_result');require(terminal['schema']=='structural_sim_run_manifest_v1' and terminal['status'] in ('completed','completed_with_failures','failed','cancelled'),'Invalid terminal outcome','corrupt_result')
 require(terminal['completed_cases']==len(completed) and terminal['total_cases']==len(receipt['cases']) and terminal['physical_time_advance'] is False,'Wrong terminal counts/meaning','corrupt_result')
 if terminal['status'] in ('completed','completed_with_failures'):require(len(completed)==len(receipt['cases']),'Incomplete completed run','corrupt_result')
 failures=sum(v['status']=='failed' for v in completed)
 require(terminal['status']!='completed' or failures==0,'Failed case in successful run','corrupt_result')
 require(terminal['status']!='completed_with_failures' or failures>0,'Missing failed case','corrupt_result')
 require(terminal['status']!='failed' or (completed and completed[-1]['status']=='failed'),'Missing terminal failure','corrupt_result')
