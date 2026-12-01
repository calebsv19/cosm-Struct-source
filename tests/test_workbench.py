"""SS4 initial implementation checks; the secondary final audit is separate."""
import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import select
import shutil
import subprocess
import sys
import tempfile

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,digest,Refusal
from ss4.storage import Workspace
from ss4.engine import run_study,prepare,host_identity
from ss4.native import identity
from ss4.results import read_run

def main():
 p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);a=p.parse_args();binary=a.binary.resolve();binroot=binary.parent;checks=0
 with tempfile.TemporaryDirectory(prefix='ss4-workflow-') as name:
  root=Path(name)
  def check(test):
   nonlocal checks;assert test;checks+=1
  def cli(command,args={},ok=True):
   r=subprocess.run([str(binroot/'structural_sim_workbench'),'--workspace',str(root),command,'--arguments',json.dumps(args)],capture_output=True,text=True,timeout=30)
   check(r.returncode==(0 if ok else 2));return json.loads(r.stdout if ok else r.stderr)
  caps=cli('capabilities');check(caps['phase']=='SS4.9' and caps['final_qualification'])
  for kind,filename in [('frame','cantilever_nodal.json'),('membrane','membrane_tension.json'),('plate','plate_2d.json')]:
   model=json.loads((ROOT/'examples'/filename).read_text());auth=cli('author_model',dict(path='models/'+kind+'.json',model=model,request_id=kind+'_author'))
   check(cli('author_model',dict(path=auth['path'],model=model,request_id=kind+'_author'))==auth)
   edited=copy.deepcopy(model);edited['gravity_m_s2']=[0,0,0]
   if edited==model:edited['materials'][0]['density_kg_m3']+=1
   check(cli('author_model',dict(path=auth['path'],model=edited,request_id=kind+'_author'),False)['status']=='conflict')
   entities=cli('inspect_entities',dict(path=auth['path']));check(entities['model_sha256']==auth['model_sha256'] and entities['entities']['nodes'][0]['id']==model['nodes'][0]['id'])
   def spec(rid):return dict(schema='structural_sim_study_v1',request_id=rid,failure_policy='stop',cases=[dict(id='one',model_path=auth['path'],model_sha256=auth['model_sha256'],load_factor=1),dict(id='two',model_path=auth['path'],model_sha256=auth['model_sha256'],load_factor=2)])
   study=spec(kind+'_cli');path=root/'study.json';path.write_bytes(encode(study));check(cli('validate_study',dict(path='study.json'))['physical_time_advance'] is False)
   run=cli('run_study',dict(path='study.json'));check(run['status']=='completed' and len(run['completed_cases'])==2)
   before={str(p):p.read_bytes() for p in (root/'runs'/study['request_id']).rglob('*') if p.is_file()};check(cli('run_study',dict(path='study.json'))['replayed']);check(before=={str(p):p.read_bytes() for p in (root/'runs'/study['request_id']).rglob('*') if p.is_file()})
   comparison=cli('compare_cases',dict(request_id=study['request_id']));check(math.isclose(comparison['cases'][1]['displacement_ratio'],2,rel_tol=1e-6));check(math.isclose(comparison['cases'][1]['energy_ratio'],4,rel_tol=1e-6))
   case=cli('read_case',dict(request_id=study['request_id'],case_id='one'));direct=cli('solve_model',dict(path=f"runs/{study['request_id']}/inputs/one.json"));check(direct==case['result'])
   check(cli('inspect_diagnostic',dict(request_id=study['request_id'],case_id='one'))['status']=='ok')
   worker_spec=spec(kind+'_worker');path.write_bytes(encode(worker_spec));r=subprocess.run([str(binroot/'structural_sim_worker'),'--workspace',str(root),'--study','study.json'],capture_output=True,text=True,timeout=30);check(r.returncode==0);check(json.loads(r.stdout)['completed_cases']==run['completed_cases'])
   # Independent copied artifact reader without original model files or native binary.
   offline=root/('offline_'+kind);offline.mkdir();shutil.copytree(root/'runs'/study['request_id'],offline/'runs'/study['request_id']);r=subprocess.run([str(binroot/'structural_sim_reader'),'--workspace',str(offline),'--request-id',study['request_id']],capture_output=True,text=True);check(r.returncode==0);check(json.loads(r.stdout)['completed_cases']==run['completed_cases'])
   corrupt=offline/'runs'/study['request_id']/'cases/one.json';raw=corrupt.read_bytes();obj=json.loads(raw);obj['model_sha256']='0'*64;corrupt.write_bytes(encode(obj));r=subprocess.run([str(binroot/'structural_sim_reader'),'--workspace',str(offline),'--request-id',study['request_id']],capture_output=True,text=True);check(r.returncode==2);corrupt.write_bytes(raw)
   # Changed request, changed pinned source, and path escapes refuse without overwriting.
   changed=spec(study['request_id']);changed['cases'][1]['load_factor']=3;path.write_bytes(encode(changed));check(cli('run_study',dict(path='study.json'),False)['status']=='conflict')
   source=root/auth['path'];raw=source.read_bytes();source.write_bytes(raw+b' ');path.write_bytes(encode(spec(kind+'_changed')));check(cli('run_study',dict(path='study.json'),False)['status']=='input_changed');source.write_bytes(raw)
  check(cli('inspect_model',dict(path='../outside.json'),False)['status']=='invalid_argument')
  (root/'symlink.json').symlink_to(root/'models/frame.json');check(cli('inspect_model',dict(path='symlink.json'),False)['status']=='invalid_argument')
  # Edited dimensions remain native-admitted; material/connection behavior is not reimplemented.
  base=encode(dict(schema='structural_sim_study_v1',request_id='dimensions',failure_policy='stop',cases=[dict(id='thin',model_path='models/plate.json',model_sha256=digest((root/'models/plate.json').read_bytes()),load_factor=1),dict(id='thick',model_path='models/plate.json',model_sha256=digest((root/'models/plate.json').read_bytes()),load_factor=1,edits=[dict(kind='panels',id='panel',field='thickness_m',value=.036)])]))
  (root/'study.json').write_bytes(base);r=cli('run_study',dict(path='study.json'));check(r['completed_cases'][1]['summary']['max_displacement_m']<r['completed_cases'][0]['summary']['max_displacement_m'])
  # Safe cancellation after one published case, retained partial output and terminal replay.
  spec=json.loads(base);spec['request_id']='cancelled';calls=0
  def cancel():
   nonlocal calls;calls+=1;return calls>1
  r=run_study(Workspace(root),binary,encode(spec),cancel);check(r['status']=='cancelled' and len(r['completed_cases'])==1)
  (root/'study.json').write_bytes(encode(spec));check(cli('run_study',dict(path='study.json'))['status']=='cancelled')
  # Reconcile publication interrupted between manifest and READY without re-solving.
  done=root/'runs/dimensions';case_bytes=(done/'cases/thin.json').read_bytes();(done/'READY').unlink();(root/'study.json').write_bytes(base);check(cli('read_run',dict(request_id='dimensions'))['status']=='interrupted');check(cli('run_study',dict(path='study.json'))['status']=='completed');check((done/'cases/thin.json').read_bytes()==case_bytes)
  check(cli('cancel_run',dict(request_id='dimensions'))['status']=='completed');check(not (done/'CANCEL').exists())
  # A crash after publishing the first case resumes the same request without replaying it.
  interrupted=json.loads(base);interrupted['request_id']='interrupted';ws=Workspace(root);original=ws.publish
  def crash(path,data):
   original(path,data)
   if path.endswith('/cases/thin.json'):raise RuntimeError('simulated publication interruption')
  ws.publish=crash
  try:run_study(ws,binary,encode(interrupted))
  except RuntimeError:pass
  check(read_run(Workspace(root),'interrupted')['status']=='interrupted');saved=(root/'runs/interrupted/cases/thin.json').read_bytes()
  check(run_study(Workspace(root),binary,encode(interrupted))['status']=='completed');check(saved==(root/'runs/interrupted/cases/thin.json').read_bytes())
  # Stale owner recovery requires proof that its PID has exited.
  (done/'LOCK').write_text(str(os.getpid()));check(cli('recover_run_lock',dict(request_id='dimensions'),False)['status']=='busy');(done/'LOCK').unlink()
  exited=subprocess.Popen([sys.executable,'-c','pass']);exited.wait();(done/'LOCK').write_text(str(exited.pid));check(cli('recover_run_lock',dict(request_id='dimensions'))['status']=='interrupted_owner_recovered')
  # Numerical failures, continue versus stop and diagnostic readback.
  free=json.loads((root/'models/plate.json').read_text());free['supports']=[];free['region_supports']=[];auth=cli('author_model',dict(path='models/free.json',model=free,request_id='free_author'))
  spec=json.loads(base);spec.update(request_id='fail_continue',failure_policy='continue');spec['cases'][0].update(model_path=auth['path'],model_sha256=auth['model_sha256']);(root/'study.json').write_bytes(encode(spec));r=cli('run_study',dict(path='study.json'));check(r['status']=='completed_with_failures');check(cli('inspect_diagnostic',dict(request_id='fail_continue',case_id='thin'))['diagnostic']['status']=='underconstrained')
  spec['request_id']='fail_stop';spec['failure_policy']='stop';(root/'study.json').write_bytes(encode(spec));r=cli('run_study',dict(path='study.json'));check(r['status']=='failed' and len(r['completed_cases'])==1)
  # Real persistent MCP study commands and native result parity, invalid notifications never mutate.
  p=subprocess.Popen([str(binroot/'structural_sim_workbench'),'--workspace',str(root),'mcp-stdio'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True);serial=0
  def rpc(method,params={}):
   nonlocal serial;serial+=1;p.stdin.write(json.dumps(dict(jsonrpc='2.0',id=serial,method=method,params=params))+'\n');p.stdin.flush();check(bool(select.select([p.stdout],[],[],30)[0]));r=json.loads(p.stdout.readline());return r
  check('error' in rpc('tools/list'));check('result' in rpc('initialize',dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='ss4-test',version='1'))));p.stdin.write(json.dumps(dict(jsonrpc='2.0',method='notifications/initialized'))+'\n');p.stdin.flush();tools=rpc('tools/list')['result']['tools'];check({t['name'] for t in tools}>= {'author_model','inspect_entities','run_study','read_run','cancel_run','inspect_diagnostic'})
  def call(command,args):
   r=rpc('tools/call',dict(name=command,arguments=args))['result'];check(not r['isError']);return r['structuredContent']
  study=json.loads(base);study['request_id']='mcp_study';(root/'study.json').write_bytes(encode(study));r=call('run_study',dict(path='study.json'));check(r['status']=='completed');check(call('read_run',dict(request_id='mcp_study'))==r);check(call('compare_cases',dict(request_id='mcp_study'))['cases'][1]['summary']==cli('compare_cases',dict(request_id='dimensions'))['cases'][1]['summary']);p.stdin.close();check(p.wait(timeout=5)==0)
 print(json.dumps(dict(checkpoint='SS4.9',assertions=checks,final_qualification=True)))
if __name__=='__main__':main()
