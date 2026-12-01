"""Independent SS4.9 host qualification; native physics remains the SS1–3 engine."""
import argparse,copy,json,math,os,shutil,signal,subprocess,sys,tempfile,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import Refusal,encode,decode,digest,study,MAX_INPUT
from ss4.storage import Workspace
from ss4.engine import run_study,prepare
from ss4.dispatch import Workbench
from ss4.results import read_run,read_case
from ss4.native import identity

def main():
 p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();binary=a.binary.resolve();checks=0;proof={}
 def check(v):
  nonlocal checks;assert v;checks+=1
 def refuses(fn):
  try:fn()
  except (Refusal,OSError,KeyError,ValueError,TypeError):check(True);return
  raise AssertionError('Expected refusal')
 with tempfile.TemporaryDirectory(prefix='ss49-proof-') as tmp:
  root=Path(tmp);ws=Workspace(root);(root/'models').mkdir()
  def model(name,source):
   value=json.loads((ROOT/'examples'/source).read_text());(root/'models'/name).write_bytes(encode(value));return value
  frame=model('frame.json','elastic_gravity_frame.json');panel=model('panel.json','membrane_two_panel.json');plate=model('plate.json','plate_2d.json')
  def spec(rid,path='models/frame.json',count=2):return dict(schema='structural_sim_study_v1',request_id=rid,failure_policy='stop',cases=[dict(id='c'+str(i),model_path=path,model_sha256=digest((root/path).read_bytes()),load_factor=i+1) for i in range(count)])
  # Closed schema / finite / capacity / native parameter admission.
  for mutation in [lambda s:s.update(extra=1),lambda s:s.update(cases=[]),lambda s:s.update(cases=s['cases']*33),lambda s:s['cases'][0].update(load_factor=-1),lambda s:s['cases'][0].update(load_factor=float('inf')),lambda s:s['cases'][0].update(model_sha256='BAD'),lambda s:s['cases'][0].update(edits=[dict(kind='panels',id='x',field='invented',value=1)])]:
   s=spec('invalid');mutation(s);refuses(lambda:study(s))
  refuses(lambda:decode(b'{"x":1,"x":2}'));refuses(lambda:decode(b'{"x":NaN}'));refuses(lambda:decode(b' '* (MAX_INPUT+1)));refuses(lambda:decode(encode([[[[[[[[[[[[[[[[[[0]]]]]]]]]]]]]]]]]])))
  app=Workbench(root,binary)
  for field,value in [('youngs_modulus_pa',-1),('poisson_ratio',.99),('density_kg_m3',-1)]:
   s=spec('badmaterial');s['cases'][0]['edits']=[dict(kind='materials',id='generic',field=field,value=value)];(root/'bad.json').write_bytes(encode(s));refuses(lambda:app.execute('validate_study',dict(path='bad.json')))
  # Actual material/dimension studies with elastic connection and assembly governing.
  for name,path in [('frame','models/frame.json'),('membrane','models/panel.json'),('plate','models/plate.json')]:
   r=run_study(ws,binary,encode(spec(name,path)));check(r['status']=='completed');check(r['completed_cases'][1]['summary']['max_utilization']>=r['completed_cases'][0]['summary']['max_utilization']);record=read_case(ws,name,'c0')[0];check(record['summary']['governing'] is not None);metrics=app.execute('inspect_diagnostic',dict(request_id=name,case_id='c0'))['metrics'];check(all(k in metrics for k in ['relative_residual','minimum_scaled_pivot','force_balance_n','moment_balance_nm']))
  joint=copy.deepcopy(frame);joint['connections'][0]['force_limits']=[0,1,1];(root/'models/joint.json').write_bytes(encode(joint));r=run_study(ws,binary,encode(spec('joint','models/joint.json')));check(r['completed_cases'][0]['summary']['governing']['kind']=='connection')
  panel['attachments'][0]['force_limits']=[1,1,0];(root/'models/panel_limit.json').write_bytes(encode(panel));r=run_study(ws,binary,encode(spec('panel_joint','models/panel_limit.json')));check(r['completed_cases'][0]['summary']['governing']['kind']=='connection');proof['multi_panel']=r
  s=spec('mixed');s['cases'][1].update(model_path='models/plate.json',model_sha256=digest((root/'models/plate.json').read_bytes()));run_study(ws,binary,encode(s));refuses(lambda:app.execute('compare_cases',dict(request_id='mixed')))
  # Positive material/dimension edits and plate connection assessment flags.
  base=model('cantilever.json','cantilever_nodal.json');base['gravity_m_s2']=[0,0,0];(root/'models/cantilever.json').write_bytes(encode(base))
  s=spec('material','models/cantilever.json');s['cases'][1]['load_factor']=1;s['cases'][1]['edits']=[dict(kind='materials',id='generic',field='youngs_modulus_pa',value=2*base['materials'][0]['youngs_modulus_pa'])]
  r=run_study(ws,binary,encode(s));check(math.isclose(r['completed_cases'][1]['summary']['max_displacement_m']*2,r['completed_cases'][0]['summary']['max_displacement_m'],rel_tol=1e-8))
  sys.path.insert(0,str(ROOT/'tests'));from test_plate_response import model as plate_model
  pair=plate_model(3,4);pair['nodes']=[dict(id=id_,x_m=x,y_m=y) for id_,x,y in [('a',0,0),('b',1,0),('c',1,1),('d',0,1),('e',1,0),('f',2,0),('g',2,1),('h',1,1)]]
  pair['panels'][0].update(id='left',nodes=['a','b','c','d']);right=copy.deepcopy(pair['panels'][0]);right.update(id='right',nodes=['e','f','g','h']);pair['panels'].append(right)
  pair['regions']=[dict(id='root',panel='left',edge=3,start=0,end=1),dict(id='left_join',panel='left',edge=1,start=0,end=1),dict(id='right_join',panel='right',edge=3,start=0,end=1)]
  pair['region_supports']=[dict(id='root_support',region='root',dof_mask=56)];pair['loads']=[dict(id='p'+x,target=x,kind='pressure',components=[0]*6,pressure_pa=-100) for x in ['left','right']]
  pair['attachments']=[dict(id='join',region_a='left_join',region_b='right_join',kind='elastic',dof_mask=56,stiffness=[1e6,1e4,1e4],force_limits=[1,1,1])];(root/'models/plate_pair.json').write_bytes(encode(pair));r=run_study(ws,binary,encode(spec('plate_pair','models/plate_pair.json')));check(r['completed_cases'][0]['summary']['governing']['kind']=='connection');check(read_case(ws,'plate_pair','c0')[0]['result']['attachments'][0]['force_assessed']);proof['plate_assembly']=r
  pair['attachments'][0].update(kind='rigid',stiffness=[0,0,0]);pair['attachments'][0].pop('force_limits');(root/'models/rigid_pair.json').write_bytes(encode(pair));run_study(ws,binary,encode(spec('rigid_pair','models/rigid_pair.json')));check(not read_case(ws,'rigid_pair','c0')[0]['result']['attachments'][0]['force_assessed'])
  # OS lock initialization failure leaves no half-owned lock; malformed crash residue refuses.
  with patch('ss4.engine.os.write',side_effect=OSError('lock write failure')):refuses(lambda:run_study(ws,binary,encode(spec('lockfailure'))))
  check(not (root/'runs/lockfailure/LOCK').exists());check(run_study(ws,binary,encode(spec('lockfailure')))['status']=='completed')
  (root/'runs/lockfailure/LOCK').write_bytes(b'');refuses(lambda:app.execute('recover_run_lock',dict(request_id='lockfailure')));(root/'runs/lockfailure/LOCK').unlink()
  # Every publication boundary: before/after atomic link; successful resume preserves bytes.
  boundaries=['receipt.json','request.json','origins/c0.json','inputs/c0.json','cases/c0.json','manifest.json','READY']
  for index,target in enumerate(boundaries):
   for when in ['before','after']:
    rid=f'crash{index}{when}';raw=encode(spec(rid));original=ws.publish;hit=False
    def crash(path,data):
     nonlocal hit
     selected=path.endswith('/'+target) and not hit
     if selected:hit=True
     if selected and when=='before':raise OSError('injected before publication')
     original(path,data)
     if selected and when=='after':raise OSError('injected after publication')
    with patch.object(ws,'publish',crash):refuses(lambda:run_study(ws,binary,raw))
    check(hit);check(not (root/'runs'/rid/'LOCK').exists());before={p.name:p.read_bytes() for p in (root/'runs'/rid).glob('cases/*.json')};r=run_study(ws,binary,raw);check(r['status']=='completed');check(all((root/'runs'/rid/'cases'/k).read_bytes()==v for k,v in before.items()))
  # Corruption matrix through both standalone readers, including recomputed case hashes.
  original=root/'runs/frame'
  mutations=[('receipt.json',lambda v:v.update(request_id='wrong')),('receipt.json',lambda v:v['cases'].reverse()),('request.json',lambda v:v['cases'][0].update(load_factor=3)),('origins/c0.json',lambda v:v.update(length_unit='mm')),('inputs/c0.json',lambda v:v.update(length_unit='mm')),('cases/c0.json',lambda v:v['summary'].update(max_utilization=99)),('cases/c0.json',lambda v:v.update(native={})),('manifest.json',lambda v:v.update(completed_cases=99))]
  for i,(path,mutate) in enumerate(mutations):
   clone=root/('corrupt'+str(i));clone.mkdir();shutil.copytree(original,clone/'runs/frame');file=clone/'runs/frame'/path;v=json.loads(file.read_bytes());mutate(v)
   if path.startswith('cases/'):
    v['payload_sha256']=digest(encode({k:x for k,x in v.items() if k!='payload_sha256'}))
   file.write_bytes(encode(v));refuses(lambda:read_run(Workspace(clone),'frame'))
   if path!='manifest.json':refuses(lambda:read_case(Workspace(clone),'frame','c0'))
  clone=root/'gap';clone.mkdir();shutil.copytree(original,clone/'runs/frame');(clone/'runs/frame/cases/c0.json').unlink();(clone/'runs/frame/READY').unlink();refuses(lambda:read_run(Workspace(clone),'frame'))
  clone=root/'badterminal';clone.mkdir();shutil.copytree(original,clone/'runs/frame');(clone/'runs/frame/READY').unlink();file=clone/'runs/frame/manifest.json';v=json.loads(file.read_bytes());v['status']='invented';file.write_bytes(encode(v));(clone/'models').mkdir();shutil.copy2(root/'models/frame.json',clone/'models/frame.json');refuses(lambda:run_study(Workspace(clone),binary,encode(spec('frame'))));check(not (clone/'runs/frame/READY').exists())
  # Infrastructure failure and result budget exhaustion cannot seal numerical success.
  with patch('ss4.engine.NativeSession.solve',side_effect=Refusal('worker_failure','injected child exit')):refuses(lambda:run_study(ws,binary,encode(spec('childexit'))))
  check(not (root/'runs/childexit/READY').exists());check(run_study(ws,binary,encode(spec('childexit')))['status']=='completed')
  with patch('ss4.engine.MAX_RESULT',1):refuses(lambda:run_study(ws,binary,encode(spec('outputbudget'))))
  check(not (root/'runs/outputbudget/READY').exists());check(not list((root/'runs/outputbudget/cases').iterdir()))
  run_study(ws,binary,encode(spec('aggregate',count=5)))
  original_read=read_case
  def large_size(*args,**kwargs):
   record,h,_=original_read(*args,**kwargs);return record,h,32*1024*1024
  with patch('ss4.results.read_case',large_size):refuses(lambda:read_run(ws,'aggregate'))
  # Actual storage bound, not a multi-gigabyte resource experiment.
  file=root/'oversize.json';file.write_bytes(b'x'*(MAX_INPUT+1));refuses(lambda:ws.read('oversize.json'));refuses(lambda:ws.publish('models/huge.json',b'x'*(32*1024*1024+1)))
  # Backend drift test with a copied executable; no source mutation.
  copyroot=root/'backend';(copyroot/'bin').mkdir(parents=True);shutil.copy2(binary,copyroot/'bin/structural_sim');shutil.copy2(binary.parent.parent/'build_identity.json',copyroot/'build_identity.json');with_binary=copyroot/'bin/structural_sim';with_binary.write_bytes(with_binary.read_bytes()+b'changed');refuses(lambda:identity(with_binary))
  # Real worker contention and process signal cancellation during an active native solve.
  heavy=copy.deepcopy(plate);heavy['panels'][0].update(divisions_x=32,divisions_y=32);(root/'models/heavy.json').write_bytes(encode(heavy));signal_rows=[]
  for sig in [signal.SIGINT,signal.SIGTERM]:
   rid='signal'+str(int(sig));s=spec(rid,'models/heavy.json',8);(root/'signal.json').write_bytes(encode(s));command=[str(binary.parent/'structural_sim_worker'),'--workspace',str(root),'--study','signal.json'];worker=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True);deadline=time.monotonic()+30;child=None
   while time.monotonic()<deadline and worker.poll() is None:
    rows=subprocess.run(['ps','-axo','pid=,ppid='],capture_output=True,text=True,check=True).stdout.splitlines()
    candidates=[int(r.split()[0]) for r in rows if len(r.split())==2 and int(r.split()[1])==worker.pid]
    if candidates and (root/'runs'/rid/'LOCK').exists():child=candidates[0];break
    time.sleep(.005)
   check(child is not None)
   competing=subprocess.run(command,capture_output=True,text=True,timeout=30);check(competing.returncode==2);check(json.loads(competing.stderr)['status']=='busy')
   worker.send_signal(sig);out,err=worker.communicate(timeout=60);check(worker.returncode==4);r=json.loads(out);check(r['status']=='cancelled' and len(r['completed_cases'])<8);check(not (root/'runs'/rid/'LOCK').exists())
   try:os.kill(child,0)
   except ProcessLookupError:check(True)
   else:raise AssertionError('Native child remains after cooperative worker shutdown')
   signal_rows.append(dict(signal=int(sig),published_cases=len(r['completed_cases']),native_child_exited=True))
  # Abrupt worker death: native child sees closed pipes, exits, and dead lock is recoverable.
  rid='hardkill';s=spec(rid,'models/heavy.json',2);(root/'signal.json').write_bytes(encode(s));worker=subprocess.Popen([str(binary.parent/'structural_sim_worker'),'--workspace',str(root),'--study','signal.json'],stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True);child=None;deadline=time.monotonic()+30
  while time.monotonic()<deadline and worker.poll() is None:
   rows=subprocess.run(['ps','-axo','pid=,ppid='],capture_output=True,text=True,check=True).stdout.splitlines();children=[int(r.split()[0]) for r in rows if len(r.split())==2 and int(r.split()[1])==worker.pid]
   if children and (root/'runs'/rid/'LOCK').exists():child=children[0];break
   time.sleep(.005)
  check(child is not None);worker.kill();worker.communicate(timeout=30);check(worker.returncode==-signal.SIGKILL);deadline=time.monotonic()+30;gone=False
  while time.monotonic()<deadline:
   try:os.kill(child,0)
   except ProcessLookupError:gone=True;break
   time.sleep(.02)
  check(gone);check((root/'runs'/rid/'LOCK').exists());check(app.execute('recover_run_lock',dict(request_id=rid))['status']=='interrupted_owner_recovered');check(run_study(ws,binary,encode(s))['status']=='completed');proof['abrupt_exit']=dict(signal=int(signal.SIGKILL),native_child_exited=True,same_request_recovered=True)
  proof['signals']=signal_rows
  # Persistent MCP oversized/invalid traffic and notification mutation refusal with continuation.
  command=[str(binary.parent/'structural_sim_workbench'),'--workspace',str(root),'mcp-stdio'];init=dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='qualifier',version='1')))
  lines=[b'{bad}\n',encode(init),encode(dict(jsonrpc='2.0',method='notifications/initialized')),encode(dict(jsonrpc='2.0',method='tools/call',params=dict(name='cancel_run',arguments=dict(request_id='frame')))),b'x'*(MAX_INPUT+10)+b'\n',encode(dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='made-up',arguments={}))),encode(dict(jsonrpc='2.0',id=3,method='ping'))]
  r=subprocess.run(command,input=b''.join(lines),capture_output=True,timeout=30);replies=[json.loads(v) for v in r.stdout.splitlines()];check(r.returncode==0);check(replies[-1]['result']=={});check(not (root/'runs/frame/CANCEL').exists());check(len(replies)==5);check(replies[0]['error']['code']==-32700)
  proof['corruption_cases']=len(mutations);proof['publication_fault_cases']=len(boundaries)*2
 a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_bytes(encode(dict(checkpoint='SS4.9',assertions=checks,proof=proof)));print(json.dumps(dict(checkpoint='SS4.9',assertions=checks)))
if __name__=='__main__':main()
