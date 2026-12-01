"""Immutable bounded local dynamic attempts; all numerical work is native."""
import os
import tempfile
from pathlib import Path
from ss4.contracts import Refusal,require,decode,encode,digest,identifier,MAX_RESULT
from ss4.native import NativeSession,identity
from ss4.engine import host_identity
from .contracts import spec,native_arguments,checkpoint_hash,LIMIT_STEPS,LIMIT_BYTES,LIMIT_SEGMENT,LIMIT_ATTEMPTS,LIMIT_SEGMENTS
from .reader import receipt,read_attempt
from .metrics import extend

def prepare(ws,binary,raw):
 value=spec(decode(raw));model=ws.read(value['model_path']);require(digest(model)==value['model_sha256'],'Model differs from pinned source digest','input_changed');native=identity(binary)
 with tempfile.TemporaryDirectory(prefix='.dynamic-validate-',dir=ws.root) as name:
  (Path(name)/'model.json').write_bytes(model)
  with NativeSession(binary,name) as session:
   opened=session.call('dynamic_open',native_arguments(value));opened['inspection']=session.call('dynamic_read',dict(expected_tick=0,inspection=True))['inspection']
 require(opened['maximum_steps']<=LIMIT_STEPS,'Dynamic worker step bound exceeded','capacity');n=opened['free_coordinates'];samples=1+opened['maximum_steps']//value['sample_every']+1;segments=(opened['maximum_steps']+value['segment_steps']-1)//value['segment_steps'];require(segments<=LIMIT_SEGMENTS,'Dynamic segment count exceeds bound','capacity');require((samples+segments)*(3*n+64)*40<=LIMIT_BYTES//2,'Estimated dynamic output exceeds bound','capacity')
 field_bytes=len(encode(opened['inspection']))*4;require(field_bytes*min(value['segment_steps'],1+(value['segment_steps']-1)//value['sample_every'])+65536<=LIMIT_SEGMENT,'Inspected segment estimate exceeds bound','capacity');require((samples+1)*field_bytes+segments*20000<=LIMIT_BYTES-1048576,'Inspected history estimate exceeds job bound','capacity')
 return value,model,native,opened

def validate(ws,binary,raw):
 value,model,native,opened=prepare(ws,binary,raw);return dict(schema='structural_sim_dynamic_validation_v1',request_id=value['request_id'],numerical_admission=True,native=native,maximum_steps=opened['maximum_steps'],free_coordinates=opened['free_coordinates'],timebase=opened['logical_time'],physical_time_advance=False,ss7_qualified=False)

def _size(ws,rid):
 root=ws.path('dynamic_runs/'+rid);total=0
 for path in root.rglob('*'):
  ws.path(str(path.relative_to(ws.root)))
  if path.is_file():total+=path.stat().st_size
 return total

def _execute(ws,binary,rid,aid,parent,cancelled):
 r,rhash=receipt(ws,rid);require(identity(binary)==r['native'] and host_identity()==r['host_sha256'],'Native/core or host source changed; resume refused','identity_mismatch');job=f'dynamic_runs/{rid}';base=job+'/attempts/'+aid
 if ws.path(base+'/attempt.json').exists():
  existing=decode(ws.read(base+'/attempt.json',MAX_RESULT));require(existing['parent_attempt']==parent,'Attempt ID is already bound to another parent','conflict');return dict(read_attempt(ws,rid,aid),replayed=True)
 require(len(list(ws.path(job+'/attempts').iterdir()))<LIMIT_ATTEMPTS,'Attempt count exceeds bound','capacity')
 previous=read_attempt(ws,rid,parent) if parent else None;initial=previous['checkpoint'] if previous else r['initial_checkpoint']
 if previous:require(previous['status']!='completed','Sealed completed trajectory needs no resume','conflict')
 remaining=r['maximum_steps']-initial['state']['tick'];estimated=(1+remaining//r['sample_every']+(remaining+r['segment_steps']-1)//r['segment_steps'])*(3*r['free_coordinates']+64)*40;require(_size(ws,rid)+estimated+65536<=LIMIT_BYTES,'Remaining dynamic output exceeds job budget','capacity')
 lock=ws.path(job+'/LOCK')
 try:fd=os.open(lock,os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600)
 except FileExistsError as e:raise Refusal('busy','One dynamic worker already owns this request') from e
 try:
  with os.fdopen(fd,'wb') as f:f.write(encode(dict(pid=os.getpid(),attempt_id=aid)));f.flush();os.fsync(f.fileno())
  ws.sync(lock.parent)
  if previous:
   current=read_attempt(ws,rid,parent);require(current['head_sha256']==previous['head_sha256'] and current['checkpoint_sha256']==previous['checkpoint_sha256'] and current['status']!='completed','Parent changed before writer ownership; read it again','conflict')
  require(len(list(ws.path(job+'/attempts').iterdir()))<LIMIT_ATTEMPTS and _size(ws,rid)+estimated+65536<=LIMIT_BYTES,'Dynamic resource admission changed before ownership','capacity')
  ws.ensure(job+'/model.json',r['model_text'].encode());ws.ensure(job+'/request.json',r['request_text'].encode());ws.directory(base);ws.directory(base+'/segments')
  desc=dict(schema='structural_sim_dynamic_attempt_v1',request_id=rid,attempt_id=aid,receipt_sha256=rhash,parent_attempt=parent,parent_head_sha256=previous['head_sha256'] if previous else None,parent_checkpoint_sha256=previous['checkpoint_sha256'] if previous else None,start_tick=initial['state']['tick'],initial_checkpoint_sha256=checkpoint_hash(initial));ws.publish(base+'/attempt.json',encode(desc));head=digest(encode(desc));last=initial['state']['tick'];index=0;checkpoint=initial;governing=previous.get('governing',{}) if previous else extend({},initial['state'],r['initial_inspection']['inspection']);status='completed';diagnostic=None;total=_size(ws,rid)
  with NativeSession(binary,ws.path(job)) as session:
   opened=session.call('dynamic_open',dict(path='model.json',expected_tick=0,**r['config']));require(opened['checkpoint']['binding']==initial['binding'],'Rebuilt coordinate/config binding changed','identity_mismatch')
   if last:session.call('dynamic_restore',dict(expected_tick=0,checkpoint=initial))
   while last<r['maximum_steps']:
    if cancelled() or ws.path(base+'/CANCEL').exists():status='cancelled';break
    require(identity(binary)==r['native'] and host_identity()==r['host_sha256'],'Source changed during trajectory','identity_mismatch');begin=last;samples=[];inspection_samples=[]
    for _ in range(min(r['segment_steps'],r['maximum_steps']-last)):
     if cancelled() or ws.path(base+'/CANCEL').exists():status='cancelled';break
     try:advanced=session.call('dynamic_advance',dict(expected_tick=last,ticks=1))
     except Refusal as e:status='failed';diagnostic=e.json();break
     checkpoint=advanced['checkpoint'];last=checkpoint['state']['tick'];inspected=session.call('dynamic_read',dict(expected_tick=last,inspection=True))['inspection'];governing=extend(governing,checkpoint['state'],inspected)
     if last%r['sample_every']==0 or last==r['maximum_steps']:samples.append(checkpoint['state']);inspection_samples.append(dict(tick=last,inspection=inspected))
    if last>begin:
     record=dict(schema='structural_sim_dynamic_segment_v1',request_id=rid,attempt_id=aid,receipt_sha256=rhash,index=index,previous_sha256=head,begin_tick=begin,end_tick=last,samples=samples,checkpoint=checkpoint,inspection_samples=inspection_samples,governing=governing,inspection_contract='every_accepted_tick_v1');data=encode(record);require(len(data)<=LIMIT_SEGMENT and total+len(data)<=LIMIT_BYTES,'Dynamic output bound reached','capacity');require(identity(binary)==r['native'] and host_identity()==r['host_sha256'],'Source changed before checkpoint publication','identity_mismatch');ws.publish(base+f'/segments/{index:06d}.json',data);total+=len(data);head=digest(data);index+=1
    if status!='completed':break
  terminal=dict(schema='structural_sim_dynamic_terminal_v1',request_id=rid,attempt_id=aid,receipt_sha256=rhash,status=status,accepted_tick=last,segment_count=index,head_sha256=head,checkpoint_sha256=checkpoint_hash(checkpoint),diagnostic=diagnostic,ss7_qualified=False,governing=governing);data=encode(terminal);ws.publish(base+'/manifest.json',data);ws.publish(base+'/READY',(digest(data)+'\n').encode());return read_attempt(ws,rid,aid)
 finally:
  ws.finish_lock(lock,base+'/READY')

def run(ws,binary,raw,cancelled=lambda:False):
 value=spec(decode(raw));rid=value['request_id'];job='dynamic_runs/'+rid
 if ws.path(job+'/receipt.json').exists():
  r,_=receipt(ws,rid);require(r['request_sha256']==digest(raw),'Request identity already binds other exact bytes','conflict')
  if ws.path(job+'/attempts/initial/attempt.json').exists():return dict(read_attempt(ws,rid),replayed=True)
  ws.directory(job+'/attempts');ws.ensure(job+'/model.json',r['model_text'].encode());ws.ensure(job+'/request.json',r['request_text'].encode());return _execute(ws,binary,rid,'initial',None,cancelled)
 value,model,native,opened=prepare(ws,binary,raw);ws.directory('dynamic_runs');ws.directory(job);ws.directory(job+'/attempts');require(not any(ws.path(job).iterdir()) or set(p.name for p in ws.path(job).iterdir())=={'attempts'},'Dynamic destination is occupied','conflict')
 receipt_value=dict(schema='structural_sim_dynamic_receipt_v1',request_id=rid,request_sha256=digest(raw),request_text=raw.decode(),model_sha256=digest(model),model_text=model.decode(),config=value['config'],config_sha256=digest(encode(value['config'])),native=native,core_sim_version=opened['core_sim_version'],host_sha256=host_identity(),maximum_steps=opened['maximum_steps'],free_coordinates=opened['free_coordinates'],dt_s=value['config']['period']['numerator']/value['config']['period']['denominator'],sample_every=value['sample_every'],segment_steps=value['segment_steps'],initial_checkpoint=opened['checkpoint'],initial_inspection=opened,inspection_contract='every_accepted_tick_v1')
 ws.ensure(job+'/receipt.json',encode(receipt_value));ws.ensure(job+'/model.json',model);ws.ensure(job+'/request.json',raw);return _execute(ws,binary,rid,'initial',None,cancelled)

def resume(ws,binary,rid,source,checkpoint_sha,aid,cancelled=lambda:False):
 identifier(rid);identifier(source);identifier(aid);require(aid!='initial' and aid!=source,'Resume requires a new explicit attempt identity');previous=read_attempt(ws,rid,source);require(previous['checkpoint_sha256']==checkpoint_sha,'Resume checkpoint changed','conflict');return _execute(ws,binary,rid,aid,source,cancelled)

def cancel(ws,rid,aid):
 view=read_attempt(ws,rid,aid)
 if view['terminal']:return dict(request_id=rid,attempt_id=aid,status=view['status'],cancellation_requested=False)
 ws.ensure(f'dynamic_runs/{rid}/attempts/{aid}/CANCEL',b'cancel at next accepted tick\n');return dict(request_id=rid,attempt_id=aid,status='cancellation_requested',safe_boundary='accepted tick; one native solve may finish')

def recover(ws,rid):
 identifier(rid);path=f'dynamic_runs/{rid}/LOCK';raw=ws.read(path,4096);value=decode(raw);pid=value['pid'];require(type(pid) is int and pid>0,'Invalid worker lock','corrupt_result')
 try:os.kill(pid,0)
 except ProcessLookupError:pass
 except PermissionError as e:raise Refusal('busy','Cannot prove worker exited') from e
 else:raise Refusal('busy','Dynamic worker is still alive')
 require(ws.read(path,4096)==raw,'Lock changed during recovery','busy');os.unlink(ws.path(path));ws.sync(ws.path('dynamic_runs/'+rid));return dict(request_id=rid,status='interrupted_owner_recovered',previous_pid=pid)
