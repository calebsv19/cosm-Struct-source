"""CP3.7 bounds, malformed-session transport continuation and repeatable offline reads."""
import argparse,hashlib,json,os,subprocess,sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ss4.contracts import Refusal,encode,decode,digest
from ss4.storage import Workspace
from ss9 import inspection,session
p=argparse.ArgumentParser();p.add_argument('--studies',type=Path,required=True);p.add_argument('--scratch',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.scratch.mkdir();checks=0;ws=Workspace(a.studies);hashes={str(f):digest(f.read_bytes()) for f in a.studies.rglob('*') if f.is_file()}
def check(x):
 global checks
 assert x;checks+=1
def refusal(fn,status=None):
 try:fn()
 except Refusal as e:check(status is None or e.status==status);return
 raise AssertionError('Expected contained refusal')
start=time.monotonic();b=inspection.bundle(ws,'free-64-cycle','restrained-64-cycle');raw=encode(b);check(len(raw)<=32*1024*1024);check(inspection.bundle(ws,'free-64-cycle','restrained-64-cycle')==b)
# Final envelope/hash bytes count too: a payload just below the actual final size
# must refuse even when pre-hash size fits. Also qualify exact accepted threshold.
old=inspection.MAX_RESULT
try:
 inspection.MAX_RESULT=len(raw)-1;refusal(lambda:inspection.bundle(ws,'free-64-cycle','restrained-64-cycle'),'capacity')
 inspection.MAX_RESULT=len(raw);check(inspection.bundle(ws,'free-64-cycle','restrained-64-cycle')==b)
finally:inspection.MAX_RESULT=old
(a.scratch/'combined.json').write_bytes(raw)
base=a.scratch/'fake';(base/'inspection_sessions/probe/responses').mkdir(parents=True);local=Workspace(base);state=base/'inspection_sessions/probe/state.json'
valid=dict(schema='structural_sim_thermal_session_v1',session_id='probe',revision=0,active=True,content_sha256='a'*64,display=dict(content_sha256='a'*64))
for value in [None,[],0,True,'bad']:
 bad=dict(valid,display=value);state.write_bytes(encode(bad));refusal(lambda:session.read(local,'probe'))
for value in [None,[],0,True,'bad']:
 state.write_bytes(encode(value));refusal(lambda:session.read(local,'probe'))
state.unlink();os.mkfifo(state);t=time.monotonic();refusal(lambda:session.read(local,'probe'));check(time.monotonic()-t<2);state.unlink();state.write_bytes(encode(valid))
request=dict(session_id='probe',request_id='bad-reply',expected_revision=0,content_sha256='a'*64,command=dict(operation='axes',value=True));reply=base/'inspection_sessions/probe/responses/bad-reply.json'
reply.write_bytes(encode(dict(request=request,request_bytes=encode(request).decode('utf-8'),status='applied',revision=1,display=None)));refusal(lambda:session.command(local,**request),'corrupt_result');check(not (state.parent/'pending.json').exists())
refusal(lambda:session.command(local,**dict(request,request_id='oversize',command=dict(operation='axes',value='x'*16384))),'capacity');check(not (state.parent/'pending.json').exists())
# Keep a persistent real MCP process alive across malformed state, then restore
# the same file and confirm successful continuation, without any solver executable.
root=Path(__file__).resolve().parents[1];proc=subprocess.Popen([sys.executable,'-B',str(root/'tools/structural_workbench.py'),'--workspace',str(base),'--native','/unused','mcp-stdio'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
def rpc(value,reply=True):
 proc.stdin.write(encode(value));proc.stdin.flush()
 return decode(proc.stdout.readline()) if reply else None
rpc(dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='qualification',version='1'))));rpc(dict(jsonrpc='2.0',method='notifications/initialized'),False)
state.write_bytes(encode(dict(valid,display=None)));r=rpc(dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='read_thermal_session',arguments=dict(session_id='probe'))));check(r['result']['isError'])
state.write_bytes(encode(valid));r=rpc(dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='read_thermal_session',arguments=dict(session_id='probe'))));check(not r['result']['isError'] and r['result']['structuredContent']==valid);proc.stdin.close();check(proc.wait(timeout=10)==0)
check(all(digest(Path(f).read_bytes())==h for f,h in hashes.items()))
a.output.write_bytes(encode(dict(status='passed',checks=checks,presentation_bytes=len(raw),repeated_readback_sha256=digest(raw),source_files_unchanged=len(hashes),wall_s=time.monotonic()-start,scope='offline/native-session boundary and actual MCP continuation; byte cap exact threshold scaled to this real payload')));print('CP3.7 offline boundary/transport PASS',checks)
