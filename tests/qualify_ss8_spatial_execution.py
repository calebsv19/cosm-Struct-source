"""Additional shell-specific durable and static-study proof, real local worker."""
import argparse,copy,json,sys,tempfile,subprocess,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,decode,digest,Refusal
from ss4.native import NativeSession
from ss4.storage import Workspace
from ss4.dispatch import Workbench
from ss7.engine import run,resume
from ss7.reader import read_attempt
from ss8_shell_models import plate,mixed
from ss8_frame_models import rotated
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();checks=0

def check(value):
 global checks
 checks+=1;assert value

def refused(call):
 try:call();raise AssertionError('accepted prohibited request')
 except Refusal:check(True)
with tempfile.TemporaryDirectory(prefix='ss8-execution-') as td:
 root=Path(td);ws=Workspace(root);workbench=Workbench(root,a.binary);m=plate(1,support='cantilever');model=encode(m);(root/'model.json').write_bytes(model)
 config=dict(spatial=True,period=dict(numerator=1,denominator=10000),steps=256,history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.02,value=1)],interpolation='smooth',outside='hold'),damping=dict(alpha_m=.1,beta_k=1e-6))
 spec=dict(schema='structural_sim_dynamic_run_v1',request_id='shell',model_path='model.json',model_sha256=digest(model),config=config,sample_every=16,segment_steps=16);result=run(ws,a.binary,encode(spec));check(result['status']=='completed');check(run(ws,a.binary,encode(spec))['replayed']);check('spatial_stress_utilization' in result['governing'])
 spec['request_id']='shell_cancel';calls=0
 def cancel():
  global calls
  calls+=1;return calls>29
 partial=run(ws,a.binary,encode(spec),cancel);check(partial['status']=='cancelled');restored=resume(ws,a.binary,'shell_cancel','initial',partial['checkpoint_sha256'],'resumed');check(restored['checkpoint']==result['checkpoint']);check(restored['governing']==result['governing'])
 # Binding includes model bytes (therefore basis and drilling), payload and schedule.
 with NativeSession(a.binary,root) as native:
  opening=dict(path='model.json',expected_tick=0,**config);initial=native.call('dynamic_open',opening)['checkpoint']
  variants=[rotated(m,.3)]
  for key,value in [('shell_drilling_factor',.002)]:
   altered=copy.deepcopy(m);altered[key]=value;variants.append(altered)
  altered=copy.deepcopy(m);altered['nodes'][1]['xyz_m'][0]+=1e-5;variants.append(altered)
  for i,changed in enumerate(variants):
   (root/'changed.json').write_bytes(encode(changed))
   try:native.call('dynamic_open',dict(opening,path='changed.json'))
   except Refusal:continue
   refused(lambda:native.call('dynamic_restore',dict(expected_tick=0,checkpoint=initial)))
  native.call('dynamic_open',opening)
  for change in [dict(period=dict(numerator=1,denominator=20000)),dict(masses=[dict(node=m['nodes'][-1]['id'],mass_kg=1,offset_m=[0,0,0],inertia_kg_m2=[.01,0,0,0,.01,0,0,0,.01])])]:
   native.call('dynamic_open',dict(opening,**change));refused(lambda:native.call('dynamic_restore',dict(expected_tick=0,checkpoint=initial)))
 # Actual killed shell worker: sparse readback during this bounded failure proof.
 spec['request_id']='shell_crash';spec['config']=dict(config,steps=1200);(root/'crash.json').write_bytes(encode(spec));child=subprocess.Popen([str(a.binary.parent/'structural_sim_worker'),'--workspace',td,'--dynamic','crash.json'],stdout=subprocess.PIPE,stderr=subprocess.PIPE)
 deadline=time.monotonic()+20;prefix=root/'dynamic_runs/shell_crash/attempts/initial/segments/000001.json'
 while not prefix.exists() and child.poll() is None and time.monotonic()<deadline:time.sleep(.02)
 check(prefix.exists() and child.poll() is None);child.kill();child.communicate(timeout=10);partial=read_attempt(ws,'shell_crash');check(partial['status']=='incomplete');workbench.execute('recover_dynamic_lock',dict(request_id='shell_crash'));recovered=resume(ws,a.binary,'shell_crash','initial',partial['checkpoint_sha256'],'after_crash');check(recovered['status']=='completed')
 with NativeSession(a.binary,root) as native:
  native.call('dynamic_open',dict(path='model.json',expected_tick=0,**spec['config']));tick=0
  while tick<1200:
   count=min(64,1200-tick);end=native.call('dynamic_advance',dict(expected_tick=tick,ticks=count));tick+=count
  check(end['checkpoint']==recovered['checkpoint'])
 # Static spatial studies share the exact existing derive/native/read/compare lane.
 study=dict(schema='structural_sim_study_v1',request_id='shell_study',failure_policy='stop',cases=[dict(id='one',model_path='model.json',model_sha256=digest(model),load_factor=1),dict(id='two',model_path='model.json',model_sha256=digest(model),load_factor=2)])
 (root/'study.json').write_bytes(encode(study));workbench.execute('validate_study',dict(path='study.json'));studied=workbench.execute('run_study',dict(path='study.json'));check(studied['status']=='completed');comparison=workbench.execute('compare_cases',dict(request_id='shell_study'));check(abs(comparison['cases'][1]['displacement_ratio']-2)<1e-8);check(abs(comparison['cases'][1]['energy_ratio']-4)<1e-8);check(workbench.execute('read_inspection',dict(request_id='shell_study',case_id='two'))['profile']=='shell_3d')
 # Actual thin native CLI is the same modal command as agent dispatch.
 expected=None
 with NativeSession(a.binary,root) as native:expected=native.call('dynamic_baseline',dict(path='model.json',spatial=True))
 actual=decode(subprocess.check_output([str(a.binary),'--input-root',td,'spatial-dynamic-baseline','model.json']));check(actual==expected)
a.output.write_bytes(encode(dict(status='pass',checks=checks,scope='SS8.12 shell histories, exact crash/resume, static studies and native CLI')));print('SS8 shell execution',checks,'checks PASS')
