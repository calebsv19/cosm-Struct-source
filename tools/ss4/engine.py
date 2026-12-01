"""Durable sequential studies with native solves and safe case-boundary recovery."""
import os
import tempfile
from pathlib import Path
from .contracts import Refusal,require,decode,encode,digest,study,derive,identifier,MAX_RESULT
from .native import NativeSession,identity
from .results import summarize,read_run,read_case

def host_identity():
 root=Path(__file__).resolve().parent
 files=[*(root.parent/'cyclic_frame').glob('*.py'),*(root.parent/'brace_gravity').glob('*.py'),*(root.parent/'confidence').glob('*.py'),*(root.parent/name for name in ['distributed_braces.py','slack_braces.py','slack_braces_diagnostics.py','axial_brace_inertia.py','loaded_braced_assembly.py','braced_frame_connections.py','braced_frame_assembly.py','frame_record_chunks.py']),*root.glob('*.py'),*(root.parent/'ss7').glob('*.py'),*(root.parent/'ss8').glob('*.py'),*(root.parent/'ss9').glob('*.py'),*(root.parent/name for name in ['structural_workbench.py','structural_worker.py','structural_reader.py','spatial_viewer.py','thermal_history_example.py'])]
 return digest(b''.join(str(p.relative_to(root.parent)).encode()+p.read_bytes() for p in sorted(files)))

def prepare(ws,binary,request_bytes):
 spec=study(decode(request_bytes));native=identity(binary);cases=[]
 for c in spec['cases']:
  origin=ws.read(c['model_path']);require(digest(origin)==c['model_sha256'],'Source model differs from pinned digest','input_changed')
  model=encode(derive(decode(origin),c));require(len(model)<=1024*1024,'Derived model exceeds bound','capacity')
  cases.append(dict(id=c['id'],origin=origin,model=model,source_sha256=digest(origin),model_sha256=digest(model)))
 return spec,native,cases

def validate_study(ws,binary,raw):
 spec,native,cases=prepare(ws,binary,raw)
 with tempfile.TemporaryDirectory(prefix='.validate-',dir=ws.root) as name,NativeSession(binary,name) as session:
  for c in cases:
   path=Path(name)/(c['id']+'.json');path.write_bytes(c['model']);session.call('spatial_validate' if decode(c['model'])['profile'] in ('frame_3d','shell_3d','assembly_3d') else 'validate',dict(path=str(path)))
 return dict(schema='structural_sim_study_validation_v1',request_id=spec['request_id'],cases=len(cases),native=native,scope='descriptors; numerical admission at solve',physical_time_advance=False)

def run_study(ws,binary,raw,cancelled=lambda:False):
 spec,native,cases=prepare(ws,binary,raw);rid=spec['request_id'];base=f'runs/{rid}';host=host_identity()
 receipt=dict(schema='structural_sim_study_receipt_v1',request_id=rid,request_sha256=digest(raw),native=native,host_sha256=host,cases=[{k:c[k] for k in ('id','source_sha256','model_sha256')} for c in cases])
 ws.directory('runs');directory=ws.path(base)
 try:directory.mkdir()
 except FileExistsError:require(directory.is_dir(),'Run path is occupied','conflict')
 # Existing initialization is recovered only when the exact accepted request matches.
 receipt_path=ws.path(base+'/receipt.json')
 if receipt_path.exists():require(decode(ws.read(base+'/receipt.json'))==receipt,'Same request ID has changed inputs/native/host identity','conflict')
 else:
  require(not any(directory.iterdir()),'Incomplete initialization needs independent inspection','interrupted')
  ws.publish(base+'/receipt.json',encode(receipt))
 try:lock=os.open(directory/'LOCK',os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600)
 except FileExistsError as e:raise Refusal('busy','Another worker owns this request; inspect before recovery') from e
 try:
  os.write(lock,str(os.getpid()).encode());os.fsync(lock)
 except OSError:
  os.close(lock);os.unlink(directory/'LOCK');ws.sync(directory);raise
 else:os.close(lock)
 try:
  ws.sync(directory)
  ws.ensure(base+'/request.json',raw);ws.directory(base+'/inputs');ws.directory(base+'/origins');ws.directory(base+'/cases')
  for c in cases:ws.ensure(base+'/origins/'+c['id']+'.json',c['origin']);ws.ensure(base+'/inputs/'+c['id']+'.json',c['model'])
  if ws.path(base+'/READY').exists():out=read_run(ws,rid);out['replayed']=True;return out
  terminal_path=ws.path(base+'/manifest.json')
  if terminal_path.exists():
   # Interrupted READY publication: verify exact case hashes before sealing.
   terminal=decode(ws.read(base+'/manifest.json'));partial=read_run(ws,rid);actual={}
   for item in partial['completed_cases']:
    _,h,_=read_case(ws,rid,item['id'],receipt);actual[item['id']]=h
   require(terminal['case_sha256']==actual and terminal['request_sha256']==digest(raw),'Interrupted terminal differs from saved cases','corrupt_result')
   # Validate the terminal before publishing its seal, using the same offline reader.
   from .results import validate_terminal
   validate_terminal(terminal,rid,receipt,partial['completed_cases'],actual)
   ws.ensure(base+'/READY',(digest(ws.read(base+'/manifest.json'))+'\n').encode());return read_run(ws,rid)
  status='completed';hashes={};output_bytes=0
  with NativeSession(binary,directory/'inputs') as session:
   for c in cases:
    require(identity(binary)==native and host_identity()==host,'Executable/source identity changed during job','identity_mismatch')
    if ws.path(base+'/cases/'+c['id']+'.json').exists():
     saved,h,size=read_case(ws,rid,c['id'],receipt);hashes[c['id']]=h;output_bytes+=size
     require(output_bytes<=128*1024*1024,'Saved run output budget exceeded','capacity')
     if saved['status']!='ok' and spec['failure_policy']=='stop':status='failed';break
     continue
    if cancelled() or ws.path(base+'/CANCEL').exists():status='cancelled';break
    try:
     result=session.solve(directory/'inputs'/(c['id']+'.json'));record=dict(status='ok',result=result,summary=summarize(result))
    except Refusal as e:
     if e.status in ('worker_failure','identity_mismatch','capacity'):raise
     record=dict(status='failed',diagnostic=e.json())
    record.update(schema='structural_sim_case_result_v1',request_id=rid,case_id=c['id'],model_sha256=c['model_sha256'],native=native,host_sha256=host)
    record['payload_sha256']=digest(encode(record));data=encode(record);output_bytes+=len(data);require(len(data)<=MAX_RESULT and output_bytes<=128*1024*1024,'Run output budget exceeded','capacity')
    require(identity(binary)==native and host_identity()==host,'Identity changed before publication','identity_mismatch')
    ws.publish(base+'/cases/'+c['id']+'.json',data);hashes[c['id']]=digest(data)
    if record['status']=='failed' and spec['failure_policy']=='stop':status='failed';break
   else:
    if any(read_case(ws,rid,c['id'],receipt)[0]['status']!='ok' for c in cases):status='completed_with_failures'
  terminal=dict(schema='structural_sim_run_manifest_v1',request_id=rid,request_sha256=digest(raw),status=status,case_sha256=hashes,completed_cases=len(hashes),total_cases=len(cases),physical_time_advance=False,final_qualification=True)
  ws.publish(base+'/manifest.json',encode(terminal));ws.publish(base+'/READY',(digest(encode(terminal))+'\n').encode());return read_run(ws,rid)
 finally:
  ws.finish_lock(directory/'LOCK',base+'/READY')

def cancel_run(ws,rid):
 identifier(rid);base=f'runs/{rid}';require(ws.path(base+'/receipt.json').exists(),'No accepted request','not_found')
 if ws.path(base+'/READY').exists():return dict(request_id=rid,status=read_run(ws,rid)['status'],cancellation_requested=False)
 ws.ensure(base+'/CANCEL',b'cancel at next case boundary\n');return dict(request_id=rid,status='cancellation_requested',safe_boundary='between cases; current solve may finish')

def recover_lock(ws,rid):
 identifier(rid);base=f'runs/{rid}';pid_bytes=ws.read(base+'/LOCK',64)
 try:pid=int(pid_bytes)
 except ValueError as e:raise Refusal('corrupt_result','Unreadable worker lock') from e
 require(pid>0,'Invalid worker PID','corrupt_result')
 try:os.kill(pid,0)
 except ProcessLookupError:pass
 except PermissionError as e:raise Refusal('busy','Cannot prove lock owner exited') from e
 else:raise Refusal('busy','Lock owner is still active')
 require(ws.read(base+'/LOCK',64)==pid_bytes,'Lock changed during inspection','busy');os.unlink(ws.path(base+'/LOCK'));ws.sync(ws.path(base));return dict(request_id=rid,status='interrupted_owner_recovered',previous_pid=pid)
