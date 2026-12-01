"""Solver-free retained-time inspection; no reconstruction or hidden integration."""
import math
from ss4.contracts import require,encode,decode,digest,MAX_RESULT
from .reader import receipt,read_attempt,read_segment
from .metrics import check_fields,VECTORS

def history(ws,rid,aid):
 r,rhash=receipt(ws,rid);require(r.get('inspection_contract')=='every_accepted_tick_v1','Legacy trajectory has no physical field snapshots','result_unavailable');view=read_attempt(ws,rid,aid)
 frames=[dict(state=r['initial_checkpoint']['state'],inspection=r['initial_inspection']['inspection'])]
 def collect(attempt):
  base=f'dynamic_runs/{rid}/attempts/{attempt}';desc=decode(ws.read(base+'/attempt.json',MAX_RESULT))
  if desc['parent_attempt']:collect(desc['parent_attempt'])
  current=read_attempt(ws,rid,attempt)
  for seg in current['segments']:
   record=decode(ws.read(base+f"/segments/{seg['index']:06d}.json",2*1024*1024))
   for state,fields in zip(record['samples'],record['inspection_samples']):frames.append(dict(state=state,inspection=fields['inspection']))
 collect(aid)
 # A terminal cancelled/failed boundary may be between retained samples. It is
 # available as a checkpoint but never manufactured into a field snapshot.
 out=dict(schema='structural_sim_dynamic_history_v1',request_id=rid,attempt_id=aid,receipt_sha256=rhash,model_sha256=r['model_sha256'],model=decode(r['model_text'].encode()),config=r['config'],status=view['status'],accepted_tick=view['accepted_tick'],frames=frames,governing=view['governing'],physical_time_advance=False,ss7_qualified=False,interpolation='none; nearest retained accepted sample; integration-step limits separate')
 require(len(encode(out))<=32*1024*1024,'History inspection exceeds32MiB; use selected-segment/tick reads','capacity');return out

def inspect(ws,rid,aid,tick):
 require(type(tick) is int and tick>=0,'Invalid retained tick');r,_=receipt(ws,rid);view=read_attempt(ws,rid,aid);require(r.get('inspection_contract')=='every_accepted_tick_v1','Legacy trajectory has no physical snapshots','result_unavailable');found=None
 if tick==0:found=dict(state=r['initial_checkpoint']['state'],inspection=r['initial_inspection']['inspection'])
 def search(attempt):
  nonlocal found
  base=f'dynamic_runs/{rid}/attempts/{attempt}';desc=decode(ws.read(base+'/attempt.json',MAX_RESULT))
  if tick<=desc['start_tick'] and desc['parent_attempt']:search(desc['parent_attempt']);return
  current=read_attempt(ws,rid,attempt)
  for seg in current['segments']:
   if seg['begin_tick']<tick<=seg['end_tick']:
    record=decode(ws.read(base+f"/segments/{seg['index']:06d}.json",2*1024*1024))
    for state,fields in zip(record['samples'],record['inspection_samples']):
     if state['tick']==tick:found=dict(state=state,inspection=fields['inspection'])
 if tick:search(aid)
 require(found is not None,'Tick has no retained physical snapshot; select an available tick','not_found')
 return dict(schema='structural_sim_dynamic_inspection_v1',request_id=rid,attempt_id=aid,model_sha256=r['model_sha256'],profile=decode(r['model_text'].encode())['profile'],status=view['status'],**found,governing=view['governing'],physical_time_advance=False)

def region(ws,rid,aid,tick,panel_id,quantity,component,bounds):
 require(quantity in VECTORS and type(component) is int and 0<=component<(2 if quantity=='average_transverse_shear_pa' else 3),'Unknown dynamic field/component');require(isinstance(bounds,list) and len(bounds)==4 and all(type(x) in (int,float) and math.isfinite(x) for x in bounds) and bounds[0]<=bounds[2] and bounds[1]<=bounds[3],'Invalid planar bounds')
 snapshot=inspect(ws,rid,aid,tick);require(not snapshot['inspection'].get('spatial'),'Planar rectangle queries do not apply to spatial snapshots; inspect raw spatial fields','unsupported');kind=VECTORS[quantity];locations=[]
 for p in snapshot['inspection']['points']:
  if p['kind'] not in (kind if isinstance(kind,tuple) else (kind,)) or panel_id and p['panel_id']!=panel_id:continue
  if p['kind']==0 and component>=p['components']:continue
  if not(bounds[0]<=p['x_m']<=bounds[2] and bounds[1]<=p['y_m']<=bounds[3]):continue
  if quantity=='joint_force' and not p['force_assessed']:continue
  locations.append(dict(id=p['id'],panel_id=p['panel_id'],kind=p['kind'],index=p['index'],x_m=p['x_m'],y_m=p['y_m'],value=p[quantity][component]))
 return dict(schema='structural_sim_dynamic_region_v1',request_id=rid,attempt_id=aid,tick=tick,time_s=snapshot['state']['time_s'],quantity=quantity,component=component,locations=locations,minimum=min(locations,key=lambda x:x['value']) if locations else None,maximum=max(locations,key=lambda x:x['value']) if locations else None,physical_time_advance=False,scope='raw retained sample locations; no spatial/temporal interpolation')
