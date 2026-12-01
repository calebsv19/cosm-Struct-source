"""SS7.10–11 real native/MCP/worker ownership, clocks, durable prefix and resume."""
import argparse,copy,json,os,select,shutil,subprocess,sys,tempfile,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.dispatch import Workbench
from ss4.storage import Workspace
from ss4.contracts import Refusal,encode,decode,digest
from ss7.engine import run,resume
from ss7.reader import read_attempt,read_segment
p=argparse.ArgumentParser();p.add_argument('--l1-core-version',help='Run the storage/restart regression against this exact core, outside historical numerical qualification');p.add_argument('--spatial',action='store_true');p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);checks=0

def check(v,message):
 global checks
 checks+=1;assert v,message

def refused(call):
 try:call()
 except Refusal:check(True,'Expected refusal')
 else:raise AssertionError('Expected refusal')

def mcp(binary,workspace,name,arguments,native=False):
 req=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS7',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list'),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name=name,arguments=arguments))]
 command=[str(binary),'--input-root',str(workspace),'mcp-stdio'] if native else [str(binary.parent/'structural_sim_workbench'),'--workspace',str(workspace),'mcp-stdio'];result=subprocess.run(command,input=''.join(json.dumps(x)+'\n' for x in req),capture_output=True,text=True,check=True);out=[json.loads(x) for x in result.stdout.splitlines()];return out[1]['result']['tools'],out[2]['result']
with tempfile.TemporaryDirectory(prefix='ss7-execution-') as td:
 root=Path(td);model=(ROOT/('examples/spatial_cantilever_static.json' if a.spatial else 'examples/cantilever_nodal.json')).read_bytes();(root/'model.json').write_bytes(model);ws=Workspace(root);app=Workbench(root,a.binary)
 support=decode(model)['supports'][0]['id'] if a.spatial else '*';config=dict(period=dict(numerator=1,denominator=10000),steps=101,history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.02,value=1)],interpolation='smooth',outside='hold'),support_motions=[dict(support_id=support,component=1,history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.02,value=.001)],interpolation='smooth',outside='hold'))]);config.update(dict(spatial=True) if a.spatial else {});opening=dict(path='model.json',expected_tick=0,**config)
 with NativeSession(a.binary,root) as s:
  opened=s.call('dynamic_open',opening);initial=opened['checkpoint'];check(opened['core_sim_version']=='0.8.1','Adopted core_sim identity');check(opened['logical_time']['ticks']==0,'Exact zero origin');s.call('dynamic_advance',dict(expected_tick=0,ticks=64));flat=s.call('dynamic_advance',dict(expected_tick=64,ticks=37))['checkpoint'];s.call('dynamic_restore',dict(expected_tick=101,checkpoint=initial));frame=s.call('dynamic_time',dict(expected_tick=0,elapsed_ticks=100,paused=False));check(frame['checkpoint']['state']['tick']==16 and frame['pending_time_ticks']==84,'Bounded frame retains backlog');paused=s.call('dynamic_time',dict(expected_tick=16,elapsed_ticks=200,paused=True));check(paused['pending_time_ticks']==84 and paused['checkpoint']['state']['tick']==16,'Pause holds backlog, ignores wall time');single=s.call('dynamic_time',dict(expected_tick=16,elapsed_ticks=0,single_step=True));check(single['pending_time_ticks']==84 and single['checkpoint']['state']['tick']==17,'Single step is explicit extra accepted time');saved=single['checkpoint'];s.call('dynamic_restore',dict(expected_tick=17,checkpoint=saved));tick=17
  while tick<101:
   result=s.call('dynamic_time',dict(expected_tick=tick,elapsed_ticks=0,paused=False));tick=result['checkpoint']['state']['tick']
  partitioned=result['checkpoint'];check(partitioned['state']==flat['state'],'Different frame partitions produce identical accepted physical state');check(result['logical_time']['seconds_numerator']==101 and result['logical_time']['seconds_denominator']==10000,'Authoritative exact logical time');check(result['pending_time_ticks']==0,'No physical time dropped')
  before=s.call('dynamic_read',dict(expected_tick=101));refused(lambda:s.call('dynamic_advance',dict(expected_tick=100,ticks=1)));check(s.call('dynamic_read',dict(expected_tick=101))==before,'Stale tick rollback')
  for field,value in [('binding','wrong'),('core_version','0.0.0'),('schema','bad')]:
   bad=copy.deepcopy(initial);bad[field]=value;refused(lambda:s.call('dynamic_restore',dict(expected_tick=101,checkpoint=bad)));check(s.call('dynamic_read',dict(expected_tick=101))==before,'Wrong checkpoint identity preserves owner')
  bad=copy.deepcopy(initial);bad['state']['a'][0]+=100;refused(lambda:s.call('dynamic_restore',dict(expected_tick=101,checkpoint=bad)));check(s.call('dynamic_read',dict(expected_tick=101))==before,'Corrupt physical state rollback');bad=copy.deepcopy(initial);bad['clock']['pending_ticks']=-1;refused(lambda:s.call('dynamic_restore',dict(expected_tick=101,checkpoint=bad)))
  for changed in [dict(period=dict(numerator=0,denominator=10)),dict(duration=dict(numerator=1,denominator=15000)),dict(steps=True)]:
   bad=dict(opening,expected_tick=101,**changed)
   if 'duration' in changed:bad.pop('steps')
   refused(lambda:s.call('dynamic_open',bad));check(s.call('dynamic_read',dict(expected_tick=101))==before,'Bad schedule preserves existing owner')
  # Same configuration with reordered keys must rebuild identical checkpoint binding.
  other=dict(reversed(list(opening.items())));other['expected_tick']=101;second=s.call('dynamic_open',other);check(second['checkpoint']==initial,'Canonical configuration identity');s.call('dynamic_restore',dict(expected_tick=0,checkpoint=saved));check(s.call('dynamic_read',dict(expected_tick=17))['pending_time_ticks']==84,'Restore retains exact pending budget')
 # Exact rational endpoints must not inherit binary tick*dt rounding.
 endpoint=dict(path='model.json',expected_tick=0,period=dict(numerator=1,denominator=10),steps=3,history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.3,value=0)],outside='reject'),support_motions=[dict(support_id=support,component=1,history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.3,value=.001)],interpolation='smooth',outside='reject'))])
 if a.spatial:endpoint['spatial']=True
 with NativeSession(a.binary,root) as s:
  s.call('dynamic_open',endpoint);end=s.call('dynamic_advance',dict(expected_tick=0,ticks=3));check(end['checkpoint']['state']['time_s']==.3 and end['logical_time']['seconds_numerator']==3 and end['logical_time']['seconds_denominator']==10,'Rational support/load endpoint accepted exactly');s.call('dynamic_restore',dict(expected_tick=3,checkpoint=end['checkpoint']));check(s.call('dynamic_read',dict(expected_tick=3))['checkpoint']==end['checkpoint'],'Canonical rational checkpoint restore')
 tools,result=mcp(a.binary,root,'dynamic_open',opening,True);check(not next(t for t in tools if t['name']=='dynamic_advance')['annotations']['readOnlyHint'],'Native mutation annotation');check(result['structuredContent']['checkpoint']==initial,'Actual native MCP open parity')
 def request(rid,steps=80):return dict(schema='structural_sim_dynamic_run_v1',request_id=rid,model_path='model.json',model_sha256=digest(model),config=dict(config,steps=steps),sample_every=3,segment_steps=8)
 ordinary=request('ordinary');(root/'ordinary.json').write_bytes(encode(ordinary));validation=app.execute('validate_dynamic',dict(path='ordinary.json'));check(validation['numerical_admission'] and not validation['physical_time_advance'],'Full numerical preflight without stepping');complete=app.execute('run_dynamic',dict(path='ordinary.json'));check(complete['status']=='completed' and complete['accepted_tick']==80,'Durable ordinary success');check(app.execute('run_dynamic',dict(path='ordinary.json'))['replayed'],'Exact request replay is read-only');segment=read_segment(ws,'ordinary','initial',0);check(segment['checkpoint']['state']['tick']==8,'Atomic segment carries end checkpoint');old_model=root/'model.json';old_model.rename(root/'hidden-model');check(app.execute('read_dynamic',dict(request_id='ordinary',attempt_id='initial'))==complete,'Offline read needs no original model');old_model.write_bytes(model)
 refused(lambda:run(ws,a.binary,b' '+encode(ordinary)))
 changed=copy.deepcopy(ordinary);changed['sample_every']=2;(root/'changed.json').write_bytes(encode(changed));refused(lambda:app.execute('run_dynamic',dict(path='changed.json')))
 cancelled=request('cancelled');raw=encode(cancelled);calls=0
 def stop():
  global calls
  calls+=1;return calls>25
 partial=run(ws,a.binary,raw,stop);check(partial['status']=='cancelled' and 0<partial['accepted_tick']<80,'Cancellation stops at accepted tick');parent_before=encode(read_attempt(ws,'cancelled'));resumed=resume(ws,a.binary,'cancelled','initial',partial['checkpoint_sha256'],'continued');check(resumed['status']=='completed','Guarded resume completes');check(resumed['checkpoint']==complete['checkpoint'],'Fresh native process resume exactly equals uninterrupted checkpoint');check(encode(read_attempt(ws,'cancelled'))==parent_before,'Cancelled parent remains immutable');refused(lambda:resume(ws,a.binary,'cancelled','initial','0'*64,'wrong'));check(resume(ws,a.binary,'cancelled','initial',partial['checkpoint_sha256'],'continued')['replayed'],'Resume attempt replay is a read')
 worker_resume=subprocess.run([str(a.binary.parent/'structural_sim_worker'),'--workspace',str(root),'--resume','cancelled','--source-attempt','initial','--checkpoint-sha256',partial['checkpoint_sha256'],'--attempt-id','worker_resume'],capture_output=True,check=True);check(decode(worker_resume.stdout)['checkpoint']==complete['checkpoint'],'Actual worker CLI resume parity')
 # Parent identity must be checked again after taking writer ownership.
 import ss7.engine as dynamic_engine
 original_read=dynamic_engine.read_attempt;parent_reads=0
 def changed_parent(*args,**kwargs):
  global parent_reads
  value=original_read(*args,**kwargs);parent_reads+=1
  if parent_reads==3:value=dict(value,head_sha256='f'*64)
  return value
 dynamic_engine.read_attempt=changed_parent
 try:refused(lambda:resume(ws,a.binary,'cancelled','initial',partial['checkpoint_sha256'],'raced_parent'))
 finally:dynamic_engine.read_attempt=original_read
 check(parent_reads==3 and not (root/'dynamic_runs/cancelled/attempts/raced_parent').exists(),'Changed parent under lock refuses before attempt publication')
 # Actual local worker executable and MCP/CLI readers share the same dispatcher.
 worker_request=request('worker');(root/'worker.json').write_bytes(encode(worker_request));worker=subprocess.run([str(a.binary.parent/'structural_sim_worker'),'--workspace',str(root),'--dynamic','worker.json'],capture_output=True,check=True);worker_result=decode(worker.stdout);check(worker_result['checkpoint']==complete['checkpoint'],'Worker and direct execution exact parity');
 for mode in ['cli','mcp','agent']:
  value=request('transport_'+mode);(root/(mode+'.json')).write_bytes(encode(value))
  if mode=='mcp':_,reply=mcp(a.binary,root,'run_dynamic',dict(path=mode+'.json'));transport_result=reply['structuredContent']
  elif mode=='cli':transport_result=decode(subprocess.check_output([str(a.binary.parent/'structural_sim_workbench'),'--workspace',str(root),'run_dynamic','--arguments',json.dumps(dict(path=mode+'.json'))]))
  else:
   packet=dict(id=1,command='run_dynamic',arguments=dict(path=mode+'.json'));reply=subprocess.run([str(a.binary.parent/'structural_sim_workbench'),'--workspace',str(root),'agent-stdio'],input=encode(packet),capture_output=True,check=True);transport_result=decode(reply.stdout)['result']
  check(transport_result['checkpoint']==complete['checkpoint'],'Actual workbench '+mode+' run parity')
 tools,read=mcp(a.binary,root,'read_dynamic',dict(request_id='worker',attempt_id='initial'));check(read['structuredContent']==worker_result,'Workbench MCP read parity');check(not next(t for t in tools if t['name']=='run_dynamic')['annotations']['readOnlyHint'],'Durable write annotation');offline=subprocess.run([str(a.binary.parent/'structural_sim_reader'),'--workspace',str(root),'--request-id','worker','--dynamic'],capture_output=True,check=True);check(decode(offline.stdout)==worker_result,'Independent solver-free CLI reader parity')
 # A numerical history-domain failure seals a truthful accepted prefix.
 failed=request('history_failure');failed['config']['history']=dict(knots=[dict(time_s=0,value=0),dict(time_s=.001,value=1)],outside='reject');out=run(ws,a.binary,encode(failed));check(out['status']=='failed' and out['accepted_tick']==10 and out['terminal']['diagnostic']['status']=='invalid_argument','Failed tick seals accepted prefix and diagnostic')
 # Publication failure after one valid segment preserves a readable prefix.
 class Interrupted(Workspace):
  def publish(self,path,data):
   if '/segments/000001.json' in path:raise Refusal('injected_failure','Stop before second segment publication')
   return super().publish(path,data)
 fault=request('publication_fault');refused(lambda:run(Interrupted(root),a.binary,encode(fault)));prefix=read_attempt(ws,'publication_fault');check(prefix['status']=='incomplete' and prefix['accepted_tick']==8,'Incomplete segment is never a durable accepted suffix');fixed=resume(ws,a.binary,'publication_fault','initial',prefix['checkpoint_sha256'],'recovered');check(fixed['checkpoint']==complete['checkpoint'],'Interrupted segment recovery exact parity')
 # All physics may be durable even if READY publication is interrupted.
 class ReadyInterrupted(Workspace):
  def publish(self,path,data):
   if path.endswith('/READY'):raise Refusal('injected_failure','Stop before terminal seal')
   return super().publish(path,data)
 ready=request('ready_fault');refused(lambda:run(ReadyInterrupted(root),a.binary,encode(ready)));prefix=read_attempt(ws,'ready_fault');check(prefix['status']=='incomplete' and prefix['accepted_tick']==80,'Unsealed terminal is not a completed verdict');sealed=resume(ws,a.binary,'ready_fault','initial',prefix['checkpoint_sha256'],'seal_recovery');check(sealed['status']=='completed' and not sealed['segments'] and sealed['checkpoint']==complete['checkpoint'],'Explicit terminal recovery does not repeat accepted physics')
 # Fail the real post-link directory sync. Reuse the request ID for readback.
 for suffix, expected_tick in [('segments/000001.json',16), ('READY',80)]:
  rid='late_segment' if expected_tick==16 else 'late_ready'
  target=f'dynamic_runs/{rid}/attempts/initial/{suffix}'
  class LateSync(Workspace):
   def sync(self,directory):
    if self.path(target).exists():
     raise OSError('injected post-link sync failure')
    super().sync(directory)
  raw=encode(request(rid))
  try:run(LateSync(root),a.binary,raw)
  except Refusal as error:check(error.status=='published_unconfirmed' and error.entity_id==target,'Late outcome identifies published path')
  else:raise AssertionError('Missing post-link diagnostic')
  replay=run(ws,a.binary,raw)
  check(replay['replayed'] and replay['accepted_tick']==expected_tick,'Same request reads committed prefix')
  if suffix=='READY':check(replay['status']=='completed','Published seal reopens complete')
  else:
   continued=resume(ws,a.binary,rid,'initial',replay['checkpoint_sha256'],'continued')
   check(continued['checkpoint']==complete['checkpoint'],'Explicit resume continues exact published prefix')
 # Tamper a sealed segment; restore its exact bytes after refusal.
 path=root/'dynamic_runs/worker/attempts/initial/segments/000000.json';original=path.read_bytes();bad=decode(original);bad['checkpoint']['state']['u'][0]+=1;path.write_bytes(encode(bad));refused(lambda:read_attempt(ws,'worker'));path.write_bytes(original);check(read_attempt(ws,'worker')['status']=='completed','Valid reader continues after corrupt fixture restored')
 # SIGKILL really leaves a durable prefix and writer lock; live lock cannot be stolen.
 long=request('crashed',steps=4000);long['segment_steps']=8;(root/'crash.json').write_bytes(encode(long));child=subprocess.Popen([str(a.binary.parent/'structural_sim_worker'),'--workspace',str(root),'--dynamic','crash.json','--announce-ready'],stdout=subprocess.PIPE,stderr=subprocess.PIPE);check(select.select([child.stdout],[],[],10)[0] and decode(child.stdout.readline())['worker_ready'],'Worker announced actual readiness');deadline=time.monotonic()+15;segment_path=root/'dynamic_runs/crashed/attempts/initial/segments/000001.json'
 while not segment_path.exists() and child.poll() is None and time.monotonic()<deadline:time.sleep(.01)
 check(segment_path.exists() and child.poll() is None,'Real worker published prefix before interruption');refused(lambda:app.execute('recover_dynamic_lock',dict(request_id='crashed')));child.kill();child.communicate(timeout=10);crashed=read_attempt(ws,'crashed');check(crashed['status']=='incomplete' and crashed['accepted_tick']>=16,'Killed worker retains verified prefix');refused(lambda:resume(ws,a.binary,'crashed','initial',crashed['checkpoint_sha256'],'busy'));app.execute('recover_dynamic_lock',dict(request_id='crashed'));recovered=resume(ws,a.binary,'crashed','initial',crashed['checkpoint_sha256'],'after_crash');check(recovered['status']=='completed' and recovered['accepted_tick']==4000,'Explicit dead-owner recovery/resume completes')
 with NativeSession(a.binary,root) as baseline:
  baseline.call('dynamic_open',dict(path='model.json',expected_tick=0,**long['config']));tick=0
  while tick<4000:
   count=min(64,4000-tick);uninterrupted=baseline.call('dynamic_advance',dict(expected_tick=tick,ticks=count));tick+=count
 check(uninterrupted['checkpoint']==recovered['checkpoint'],'Killed-worker resume exactly matches uninterrupted4000 steps')
 real=request('external_cancel',steps=4000);(root/'external.json').write_bytes(encode(real));child=subprocess.Popen([str(a.binary.parent/'structural_sim_worker'),'--workspace',str(root),'--dynamic','external.json'],stdout=subprocess.PIPE,stderr=subprocess.PIPE);deadline=time.monotonic()+15;path=root/'dynamic_runs/external_cancel/attempts/initial/segments/000001.json'
 while not path.exists() and child.poll() is None and time.monotonic()<deadline:time.sleep(.01)
 check(path.exists() and child.poll() is None,'External cancellation has active workload');start=time.monotonic();cancel=app.execute('cancel_dynamic',dict(request_id='external_cancel',attempt_id='initial'));out,err=child.communicate(timeout=10);cancelled_result=decode(out);check(cancel['cancellation_requested'] if 'cancellation_requested' in cancel else cancel['status']=='cancellation_requested','Actual cancel command');check(cancelled_result['status']=='cancelled' and child.returncode==4 and time.monotonic()-start<5,'Actual worker cancellation bounded at accepted tick');terminal_before=encode(read_attempt(ws,'external_cancel'));refused(lambda:resume(ws,a.binary,'external_cancel','initial','f'*64,'bad_parent'));check(encode(read_attempt(ws,'external_cancel'))==terminal_before,'Rejected resume preserves cancelled parent')
 term=request('signal_cancel',steps=4000);(root/'term.json').write_bytes(encode(term));child=subprocess.Popen([str(a.binary.parent/'structural_sim_worker'),'--workspace',str(root),'--dynamic','term.json'],stdout=subprocess.PIPE,stderr=subprocess.PIPE);deadline=time.monotonic()+15;path=root/'dynamic_runs/signal_cancel/attempts/initial/segments/000001.json'
 while not path.exists() and child.poll() is None and time.monotonic()<deadline:time.sleep(.01)
 check(path.exists() and child.poll() is None,'Signal cancellation has active workload');child.terminate();out,err=child.communicate(timeout=10);check(decode(out)['status']=='cancelled' and child.returncode==4,'SIGTERM preserves a readable cancelled prefix')
 # Delivered examples must be admitted and complete through the real worker.
 for name in ([] if a.spatial else ['dynamic_cantilever_nodal_base.json','dynamic_membrane_tension_base.json','dynamic_plate_shelf_patch_base.json']):
  raw=(ROOT/'examples'/name).read_bytes();value=decode(raw);path=root/value['model_path'];path.parent.mkdir(exist_ok=True,parents=True);path.write_bytes((ROOT/value['model_path']).read_bytes());(root/'examples'/name).write_bytes(raw);result=subprocess.run([str(a.binary.parent/'structural_sim_worker'),'--workspace',str(root),'--dynamic','examples/'+name],capture_output=True,check=True);check(decode(result.stdout)['status']=='completed','Delivered dynamic example '+name)
 # Preserve selected tiny artifacts for the next checkpoint; all test workspaces are disposable.
 (a.output/'selected-parent.json').write_bytes(parent_before);(a.output/'selected-completed-checkpoint.json').write_bytes(encode(complete['checkpoint']));(a.output/'selected-request.json').write_bytes(encode(ordinary))
contract=json.loads((ROOT/('config/ss8_spatial_dynamics.json' if a.spatial else 'config/ss7_execution.json')).read_text())
expected_core=a.l1_core_version or contract['core_version']
check(identity(a.binary)['core_version']==expected_core,'Selected core identity')
check(contract['budgets']['physical_relative_residual']==1e-10 and contract['budgets']['matched_discrete_trace_relative']==1e-6,'Frozen budgets')
report=dict(status='pass',scope='L1 persistence and restart' if a.l1_core_version else ('SS8.12' if a.spatial else 'SS7.10–SS7.11'),spatial=a.spatial,ss7_qualified=False,contract=contract,checks=checks,native=identity(a.binary),host_sha256=__import__('ss4.engine',fromlist=['host_identity']).host_identity(),test_sha256=digest(Path(__file__).read_bytes()));(a.output/'report.json').write_bytes(encode(report));print('SS7 clocks/durable execution',checks,'checks PASS')
