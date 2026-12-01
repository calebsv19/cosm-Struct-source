"""Offline immutable-segment verification and prefix reading; no native imports."""
import math
from ss4.contracts import closed,require,identifier,decode,encode,digest,Refusal,MAX_RESULT
from .metrics import extend,check_fields,check_envelope
from .contracts import spec,checkpoint_hash,LIMIT_BYTES,LIMIT_SEGMENT,LIMIT_ATTEMPTS,LIMIT_SEGMENTS

def receipt(ws,rid):
 identifier(rid);raw=ws.read(f'dynamic_runs/{rid}/receipt.json',MAX_RESULT);r=decode(raw);require(r['schema']=='structural_sim_dynamic_receipt_v1' and r['request_id']==rid,'Invalid dynamic receipt','corrupt_result')
 request=spec(decode(r['request_text'].encode()));require(request['request_id']==rid and request['model_sha256']==r['model_sha256'] and request['config']==r['config'] and r['config_sha256']==digest(encode(r['config'])) and request['sample_every']==r['sample_every'] and request['segment_steps']==r['segment_steps'],'Receipt configuration differs from sealed request','corrupt_result')
 require(digest(r['request_text'].encode())==r['request_sha256'] and digest(r['model_text'].encode())==r['model_sha256'],'Frozen inputs differ from receipt','corrupt_result')
 if r.get('inspection_contract'):
  require(r['inspection_contract']=='every_accepted_tick_v1' and r['initial_inspection']['checkpoint']==r['initial_checkpoint'],'Initial inspected checkpoint differs','corrupt_result');check_fields(r['initial_inspection']['inspection'])
 return r,digest(raw)

def state_ok(state,r):
 n=r['free_coordinates'];keys={'tick','coordinates','u','v','a','time_s','reduced_strain_energy_j','reduced_kinetic_energy_j','reduced_damping_power_w','relative_residual','load_factor','reduced_effective_work_j','reduced_dissipated_work_j','reduced_energy_balance_j','full_strain_energy_j','full_kinetic_energy_j','applied_work_j','support_work_j','full_dissipated_work_j','support_quadrature_defect_j','full_energy_balance_j'};require(set(state)==keys,'Checkpoint state schema differs','corrupt_result');tick=state.get('tick');require(type(tick) is int and 0<=tick<=r['maximum_steps'] and state.get('coordinates')==n,'Invalid history coordinate/tick','corrupt_result');period=r['config']['period'];require(state.get('time_s')==tick*period['numerator']/period['denominator'],'History is off authoritative step grid','corrupt_result')
 for key in ['u','v','a']:require(isinstance(state.get(key),list) and len(state[key])==n and all(type(x) in (int,float) and math.isfinite(x) for x in state[key]),'Invalid accepted history vector','corrupt_result')
 for key,value in state.items():
  if key not in ['u','v','a','tick','coordinates']:require(type(value) in (int,float) and math.isfinite(value),'Invalid history diagnostic','corrupt_result')
 require(0<=state['relative_residual']<=1e-10 and state['full_dissipated_work_j']>=0 and state['reduced_dissipated_work_j']>=0,'History failed physical admission','corrupt_result')

def read_attempt(ws,rid,aid='initial',_seen=()):
 identifier(aid);require(aid not in _seen and len(_seen)<LIMIT_ATTEMPTS,'Cyclic/deep dynamic attempt history','corrupt_result');r,rhash=receipt(ws,rid);base=f'dynamic_runs/{rid}/attempts/{aid}';desc_raw=ws.read(base+'/attempt.json',MAX_RESULT);desc=decode(desc_raw);require(desc['schema']=='structural_sim_dynamic_attempt_v1' and desc['attempt_id']==aid and desc['request_id']==rid and desc['receipt_sha256']==rhash,'Dynamic attempt identity mismatch','corrupt_result')
 parent=desc['parent_attempt'];initial=r['initial_checkpoint']
 if parent is not None:
  previous=read_attempt(ws,rid,parent,_seen+(aid,));require(previous['head_sha256']==desc['parent_head_sha256'] and previous['checkpoint_sha256']==desc['parent_checkpoint_sha256'],'Resume parent changed','corrupt_result');initial=previous['checkpoint']
 else:require(aid=='initial','Only initial attempt may have no parent','corrupt_result')
 require(checkpoint_hash(initial)==desc['initial_checkpoint_sha256'] and desc['start_tick']==initial['state']['tick'],'Initial resume checkpoint mismatch','corrupt_result');state_ok(initial['state'],r);governing=previous.get('governing',{}) if parent is not None else extend({},initial['state'],r['initial_inspection']['inspection']) if r.get('inspection_contract') else {};head=digest(desc_raw);checkpoint=initial;last=initial['state']['tick'];segments=[];total_bytes=len(desc_raw);seal=None
 try:seal=ws.read(base+'/READY',128)
 except Refusal as e:
  if e.status!='not_found':raise
 directory=ws.path(base+'/segments');files=sorted(directory.glob('*.json')) if directory.exists() else [];require(len(files)<=LIMIT_SEGMENTS,'History segment count exceeds bound','capacity')
 for index,path in enumerate(files):
  require(path.name==f'{index:06d}.json','History segment sequence gap','corrupt_result');raw=ws.read(base+'/segments/'+path.name,LIMIT_SEGMENT);total_bytes+=len(raw);require(total_bytes<=LIMIT_BYTES,'History output exceeds bound','capacity');s=decode(raw)
  require(s['schema']=='structural_sim_dynamic_segment_v1' and s['request_id']==rid and s['attempt_id']==aid and s['index']==index and s['receipt_sha256']==rhash and s['previous_sha256']==head,'History chain identity mismatch','corrupt_result')
  require(s['begin_tick']==last and last<s['end_tick']<=min(last+r['segment_steps'],r['maximum_steps']),'Invalid segment interval','corrupt_result');end=s['checkpoint'];require(end['schema']==r['initial_checkpoint']['schema'] and end['binding']==initial['binding'] and end['core_version']==initial['core_version'] and end['state']['tick']==s['end_tick'],'Checkpoint identity/tick mismatch','corrupt_result');state_ok(end['state'],r)
  previous_tick=last
  for sample in s['samples']:
   state_ok(sample,r);require(previous_tick<sample['tick']<=s['end_tick'] and (sample['tick']%r['sample_every']==0 or sample['tick']==r['maximum_steps']),'Invalid decimated sample sequence','corrupt_result');previous_tick=sample['tick']
  expected=[x for x in range(last+1,s['end_tick']+1) if x%r['sample_every']==0 or x==r['maximum_steps']];require([x['tick'] for x in s['samples']]==expected,'Missing history samples','corrupt_result')
  if s['samples'] and s['samples'][-1]['tick']==s['end_tick']:require(s['samples'][-1]==end['state'],'Saved segment-end sample differs from checkpoint','corrupt_result')
  if r.get('inspection_contract'):
   require(s.get('inspection_contract')==r['inspection_contract'] and [x['tick'] for x in s.get('inspection_samples',[])]==expected,'Missing inspected samples','corrupt_result');candidate=s.get('governing');check_envelope(candidate,s['end_tick'],r['config']['period'])
   for k,v in governing.items():require(k in candidate and candidate[k]['minimum']['value']<=v['minimum']['value'] and candidate[k]['maximum']['value']>=v['maximum']['value'],'Governing envelope lost prefix','corrupt_result')
   for sample,fields in zip(s['samples'],s['inspection_samples']):
    check_fields(fields['inspection']);observed=extend({},sample,fields['inspection'])
    for k,v in observed.items():require(k in candidate and candidate[k]['minimum']['value']<=v['minimum']['value'] and candidate[k]['maximum']['value']>=v['maximum']['value'],'Governing envelope excludes saved observation','corrupt_result')
   governing=candidate
  head=digest(raw);checkpoint=end;last=s['end_tick'];segments.append(dict(index=index,begin_tick=s['begin_tick'],end_tick=last,sha256=head,bytes=len(raw)))
 status='incomplete';terminal=None
 if seal is not None:
  terminal_raw=ws.read(base+'/manifest.json',MAX_RESULT);require(seal==(digest(terminal_raw)+'\n').encode(),'Dynamic terminal seal mismatch','corrupt_result');terminal=decode(terminal_raw);require(terminal['schema']=='structural_sim_dynamic_terminal_v1' and terminal['receipt_sha256']==rhash and terminal['request_id']==rid and terminal['attempt_id']==aid and terminal['head_sha256']==head and terminal['checkpoint_sha256']==checkpoint_hash(checkpoint) and terminal['accepted_tick']==last and terminal['segment_count']==len(segments),'Dynamic terminal/prefix mismatch','corrupt_result');require(not r.get('inspection_contract') or terminal.get('governing')==governing,'Terminal governing mismatch','corrupt_result');status=terminal['status'];require(status in ('completed','cancelled','failed') and (status!='completed' or last==r['maximum_steps']),'Invalid dynamic terminal status','corrupt_result')
 return dict(schema='structural_sim_dynamic_read_v1',request_id=rid,attempt_id=aid,status=status,accepted_tick=last,maximum_steps=r['maximum_steps'],head_sha256=head,checkpoint_sha256=checkpoint_hash(checkpoint),checkpoint=checkpoint,segments=segments,terminal=terminal,physical_time_advance=True,ss7_qualified=False,governing=governing)

def read_segment(ws,rid,aid,index):
 require(type(index) is int and 0<=index<LIMIT_SEGMENTS,'Invalid segment index');view=read_attempt(ws,rid,aid);require(index<len(view['segments']),'No accepted segment','not_found');return decode(ws.read(f'dynamic_runs/{rid}/attempts/{aid}/segments/{index:06d}.json',LIMIT_SEGMENT))
