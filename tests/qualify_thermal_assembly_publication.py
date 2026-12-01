"""CP4.9 final cancellation boundary, model bytes and isolated solve resources."""
import argparse,copy,resource,subprocess,sys,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,decode,digest,Refusal,MAX_RESULT
from ss4.dispatch import Workbench
from ss4.storage import Workspace
from ss4.native import NativeSession
from ss9.assembly_reader import read
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--fixtures',type=Path,required=True);p.add_argument('--scratch',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.scratch.mkdir();ws=Workspace(a.scratch);app=Workbench(a.scratch,a.binary,a.thermal_native);checks=0
f=a.fixtures/'thermal_runs/capacity-eight';spec=decode((f/'request.json').read_bytes());model=(f/'template.json').read_bytes();spec['request_id']='publication-proof';(a.scratch/spec['model_path']).write_bytes(model)
for source in spec['sources']:(a.scratch/source['result_path']).write_bytes((f/('source-'+source['id']+'.json')).read_bytes())
def check(v,why):
 global checks
 assert v,why;checks+=1
def write(): (a.scratch/'request.json').write_bytes(encode(spec))
def refuse(fn,label):
 try:fn()
 except Refusal as e:check(True,label);return e
 else:raise AssertionError('Expected refusal '+label)
# Exact model byte ceiling is an ordinary valid descriptor with whitespace.
padded=model+b' '*(1024*1024-len(model));(a.scratch/spec['model_path']).write_bytes(padded);spec['model_sha256']=digest(padded);write();check(app.execute('preview_thermal_history',dict(path='request.json'))['model']['profile']=='frame_3d','exact1MiB model')
(a.scratch/spec['model_path']).write_bytes(padded+b' ');check(refuse(lambda:app.execute('preview_thermal_history',dict(path='request.json')),'model byte bound').status=='capacity','over model status')
(a.scratch/spec['model_path']).write_bytes(model);spec['model_sha256']=digest(model);write()
call=NativeSession.call;exit_=NativeSession.__exit__;solved=False;cancel=False
def called(self,op,args):
 global solved
 r=call(self,op,args)
 if op=='spatial_solve':solved=True
 return r
def exited(self,*args):
 global cancel
 r=exit_(self,*args)
 if solved:cancel=True
 return r
app.cancelled=lambda:cancel
with patch.object(NativeSession,'call',called),patch.object(NativeSession,'__exit__',exited):
 e=refuse(lambda:app.execute('run_thermal_history',dict(path='request.json')),'final prepublication cancel');check(e.status=='cancelled' and e.message=='Assembly cancelled before publication','actual final checkpoint')
check(not (a.scratch/'thermal_runs').exists(),'final cancellation publishes no files');app.cancelled=lambda:False
publication=dict(calls=0,bytes=0,wall_s=0);ensure=Workspace.ensure

def timed(self,path,raw):
 t=time.monotonic();r=ensure(self,path,raw)
 if path.startswith('thermal_runs/'):
  publication['calls']+=1;publication['bytes']+=len(raw);publication['wall_s']+=time.monotonic()-t
 return r
with patch.object(Workspace,'ensure',timed):accepted=app.execute('run_thermal_history',dict(path='request.json'))
check(accepted==read(ws,'publication-proof'),'ordinary publication and solver-free reopen')
folder=a.scratch/'thermal_runs/publication-proof';check(publication['calls']==len(accepted['receipt']['files'])+2,'receipt/files/READY count')
# Isolated native child measurement, excluding Python and Thermal validators.
case=accepted['receipt']['cases'][0];input_=encode(dict(id=1,command='spatial_solve',arguments=dict(path='model.json',thermal_path=case['thermal_path'],load_factor=1)))
rss=a.scratch/'native-resource.txt';t=time.monotonic();proc=subprocess.run(['/usr/bin/time','-l','-o',str(rss),str(a.binary),'--input-root',str(folder),'agent-stdio'],input=input_,capture_output=True,check=True);wall=time.monotonic()-t;result=decode(proc.stdout,MAX_RESULT);check(result['ok'],'isolated native solve')
peak=next(int(x.split()[0]) for x in rss.read_text().splitlines() if 'maximum resident set size' in x);check(result['result']['scratch_bytes']<=128*1024*1024,'native scratch bound')
# Accepted files are not authenticated against a maliciously rewritten receipt;
# this gate proves ordinary corruption and closed filename admission only.
raw=(folder/'receipt.json').read_bytes();receipt=decode(raw);receipt['files']['../outside.json']='0'*64;(folder/'receipt.json').write_bytes(encode(receipt));(folder/'READY').write_bytes((digest(encode(receipt))+'\n').encode())
check(refuse(lambda:read(ws,'publication-proof'),'unsafe receipt filename').status=='corrupt_result','path admission');(folder/'receipt.json').write_bytes(raw);(folder/'READY').write_bytes((digest(raw)+'\n').encode());check(read(ws,'publication-proof')==accepted,'restore sealed payload')
a.output.write_bytes(encode(dict(status='passed',checks=checks,native_child_peak_rss_bytes=peak,native_call_wall_s=wall,native_scratch_bytes=result['result']['scratch_bytes'],publication=publication,driver_peak_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,scope='Native child RSS excludes driver/validators; publication times only immutable ensure calls, excluding solve/hash preparation; selected fixture/host, no general performance promise')));print('Publication/cancellation/resource PASS',checks)
