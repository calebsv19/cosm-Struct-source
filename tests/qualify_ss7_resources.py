"""Selected macOS workload/RSS, output admission and transactional resource bounds."""
import argparse,copy,json,os,re,subprocess,sys,tempfile,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,digest,Refusal
from ss4.storage import Workspace
from ss4.native import identity
from ss7.engine import prepare,run
from ss7.reader import read_attempt
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--sanitized',action='store_true');a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);checks=0;rows=[]
def check(v,msg):
 global checks
 checks+=1;assert v,msg
def refused(fn):
 try:fn()
 except Refusal:check(True,'Required admission refusal');return
 raise AssertionError('Expected bounded refusal')
with tempfile.TemporaryDirectory(prefix='ss7-resources-') as td:
 root=Path(td);ws=Workspace(root)
 for name in ['cantilever_nodal','ss6_connected_plate_patch']:
  model=json.loads((ROOT/'examples'/(name+'.json')).read_bytes())
  for panel in model['panels']:panel['divisions_x']=2;panel['divisions_y']=2
  raw=encode(model);(root/'model.json').write_bytes(raw);request=dict(schema='structural_sim_dynamic_run_v1',request_id=name,model_path='model.json',model_sha256=digest(raw),config=dict(period=dict(numerator=1,denominator=100000),steps=128),sample_every=16,segment_steps=16);(root/'request.json').write_bytes(encode(request));start=time.monotonic();proc=subprocess.run(['/usr/bin/time','-l',str(a.binary.parent/'structural_sim_worker'),'--workspace',str(root),'--dynamic','request.json'],capture_output=True,timeout=60);elapsed=time.monotonic()-start;check(proc.returncode==0,proc.stderr.decode());saved=read_attempt(ws,name);check(saved['status']=='completed' and saved['accepted_tick']==128,'Actual bounded workload completes');match=re.search(rb'(\d+)\s+maximum resident set size',proc.stderr);check(match is not None,'Actual macOS RSS');rss=int(match[1]);size=sum(f.stat().st_size for f in (root/'dynamic_runs'/name).rglob('*') if f.is_file());check(size<=64*1024*1024,'Actual output bound');check(rss<768*1024*1024 if a.sanitized else rss<512*1024*1024,'Selected process RSS budget');check(elapsed<60,'Selected wall time budget');rows.append(dict(name=name,steps=128,seconds=elapsed,max_rss_bytes=rss,saved_bytes=size,maximum_steps=saved['maximum_steps']));(a.output/(name+'-time.txt')).write_bytes(proc.stderr)
  # All admission failures happen before creating a request receipt.
  for key,value in [('steps',16385)]:
   bad=copy.deepcopy(request);bad['request_id']='oversized_steps';bad['config'][key]=value;refused(lambda:run(ws,a.binary,encode(bad)));check(not (root/'dynamic_runs/oversized_steps/receipt.json').exists(),'Step refusal precedes publication')
  bad=copy.deepcopy(request);bad['config']['steps']=16384;bad['sample_every']=1;bad['segment_steps']=1;bad['request_id']='oversized_output';refused(lambda:run(ws,a.binary,encode(bad)));check(not (root/'dynamic_runs/oversized_output/receipt.json').exists(),'Segment/output refusal precedes publication')
  bad=copy.deepcopy(request);bad['request_id']='tiny_budget'
  with patch('ss7.engine.LIMIT_BYTES',1024):refused(lambda:run(ws,a.binary,encode(bad)))
  check(not (root/'dynamic_runs/tiny_budget/receipt.json').exists(),'Byte refusal precedes publication')
 (a.output/'report.json').write_bytes(encode(dict(status='pass',checks=checks,cases=rows,native=identity(a.binary),sanitized=a.sanitized,scope='selected128-step frame/connected-plate process RSS; core estimated128MiB is distinct; signal/crash/cancel coverage in execution matrix; no arbitrary workload capacity',ss7_qualified=False)))
print('SS7 selected resources',checks,'checks PASS')
