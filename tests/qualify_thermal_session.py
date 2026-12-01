"""CP3.7 real native command budget, suspended-owner timeout recovery and resources."""
import argparse,json,os,shutil,signal,subprocess,sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ss4.contracts import encode,decode,Refusal,digest
from ss4.storage import Workspace
from ss9.session import read,command
p=argparse.ArgumentParser();p.add_argument('--gui',type=Path,required=True);p.add_argument('--studies',type=Path,required=True);p.add_argument('--scratch',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--hold',type=float,default=0);p.add_argument('--assembly',action='store_true');a=p.parse_args();a.scratch.mkdir();wsroot=a.scratch/'workspace';wsroot.mkdir();shutil.copytree(a.studies/'thermal_runs',wsroot/'thermal_runs');ws=Workspace(wsroot);checks=0;original={str(f):digest(f.read_bytes()) for f in wsroot.joinpath('thermal_runs').rglob('*') if f.is_file()}
def check(x):
 global checks
 assert x;checks+=1
log=(a.scratch/'native.log').open('wb');resource=a.scratch/'native-resource.txt';binary=[str(a.gui),'--workspace',str(wsroot),'--thermal-history','capacity-reuse' if a.assembly else 'free-64-cycle',* ([] if a.assembly else ['--thermal-compare','restrained-64-cycle']),'--inspection-session','budget','--frames','1000000','--readback',str(a.scratch/'native.json')]
# time measures exactly its native child; this is not aggregate fleet/driver RSS.
proc=subprocess.Popen(['/usr/bin/time','-l','-o',str(resource),*binary],stdout=log,stderr=log);pid=None;stopped=False;started=time.monotonic()
try:
 path=wsroot/'inspection_sessions/budget';deadline=time.monotonic()+30
 while not (path/'state.json').exists():
  check(proc.poll() is None);assert time.monotonic()<deadline;time.sleep(.1)
 s=read(ws,'budget');pid=s['pid'];check(s['active'])
 # Stop only this newly launched native PID, publish a bounded request and prove
 # timeout leaves that exact identity pending. Resume and reconcile same request.
 os.kill(pid,signal.SIGSTOP);stopped=True
 args=dict(session_id='budget',request_id='resume-same',expected_revision=s['revision'],content_sha256=s['content_sha256'],command=(dict(operation='source',value='source0') if a.assembly else dict(operation='axes',value=False)))
 t=time.monotonic()
 try:command(ws,**args)
 except Refusal as e:check(e.status=='pending')
 else:raise AssertionError('Suspended owner must time out')
 timeout=time.monotonic()-t;check(4.8<=timeout<8);check(decode((path/'pending.json').read_bytes())==args)
 os.kill(pid,signal.SIGCONT);stopped=False;reply=command(ws,**args);check(reply['status']=='applied');
 if a.assembly:check(len(reply['linked']['source_cells'])==64)
 check(command(ws,**args)==reply);check(len(list((path/'responses').glob('*.json')))==1)
 # Reuse the complete immutable study source. Requests change display only and
 # include refused commands, which consume the same bounded command budget.
 for i in range(1,256):
  s=read(ws,'budget');op=dict(operation='quantity',value='not-a-field') if i%17==0 else dict(operation='axes',value=bool(i%2))
  r=command(ws,session_id='budget',request_id=f'command-{i}',expected_revision=s['revision'],content_sha256=s['content_sha256'],command=op)
  check(r['status']==('refused' if i%17==0 else 'applied'))
 check(proc.wait(timeout=30)==0);closed=read(ws,'budget');check(not closed['active']);check(len(list((path/'responses').glob('*.json')))==256);check(not (path/'pending.json').exists())
 try:command(ws,session_id='budget',request_id='command-257',expected_revision=closed['revision'],content_sha256=closed['content_sha256'],command=dict(operation='axes',value=True))
 except Refusal as e:check(e.status=='closed')
 else:raise AssertionError('Closed budget must refuse')
 check(all(digest(Path(f).read_bytes())==h for f,h in original.items()))
 text=resource.read_text();rss=next(int(line.split()[0]) for line in text.splitlines() if 'maximum resident set size' in line);disk=sum(f.stat().st_size for f in path.rglob('*') if f.is_file());check(disk<16*1024*1024)
 a.output.write_bytes(encode(dict(status='passed',checks=checks,processed_commands=256,responses=256,timeout_s=timeout,native_peak_rss_bytes=rss,native_wall_s=time.monotonic()-started,session_bytes=disk,source_files_unchanged=len(original),resource_scope='macOS time -l native child peak RSS; strict/sanitizer overhead separate; selected fixture/host only')));print('Native timeout/budget/resource PASS',checks)
finally:
 if stopped and pid:os.kill(pid,signal.SIGCONT)
 if proc.poll() is None:
  if pid:
   try:os.kill(pid,signal.SIGTERM)
   except ProcessLookupError:pass
  proc.wait(timeout=10)
 log.close()
