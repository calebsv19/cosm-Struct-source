"""Only adapter to the existing native session/command/core calculations."""
import json
import os
import time
import select
import subprocess
from pathlib import Path
from .contracts import Refusal,require,decode,digest,MAX_RESULT

def identity(binary):
 binary=Path(binary).resolve(strict=True);record=decode((binary.parent.parent/'build_identity.json').read_bytes());require(digest(binary.read_bytes())==record['binary_sha256'],'Native binary differs from build identity','identity_mismatch')
 if record.get('schema')=='structural_sim_portable_native_identity_v1':
  from .portable_native import verify
  verify(binary,record)
 else:
  for name,h in record['inputs'].items():require(digest(Path(name).read_bytes())==h,'Native source differs from build identity','identity_mismatch')
 return dict(binary_sha256=record['binary_sha256'],core_version=core_version(record),program_version=(Path(__file__).resolve().parents[2]/'VERSION').read_text().strip())

def core_version(record):
 if record.get('schema')=='structural_sim_portable_native_identity_v1':return record['core_version']
 for path in record['inputs']:
  if path.endswith('/core_structural/VERSION'):return Path(path).read_text().strip()
 raise Refusal('identity_mismatch','Native identity lacks core version')

class NativeSession:
 def __init__(self,binary,root):
  self.binary=str(Path(binary).resolve());self.identity=identity(self.binary);self.serial=0;self.revision=0
  self.p=subprocess.Popen([self.binary,'--input-root',str(Path(root).resolve()),'agent-stdio'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,bufsize=0)
 def call(self,command,args):
  self.serial+=1;request=dict(id=self.serial,command=command,arguments=args)
  self.p.stdin.write((json.dumps(request,allow_nan=False)+'\n').encode());self.p.stdin.flush()
  deadline=time.monotonic()+120;raw=b''
  while not raw.endswith(b'\n'):
   left=deadline-time.monotonic();require(left>0 and select.select([self.p.stdout],[],[],max(0,left))[0],'Native response timed out','worker_failure')
   chunk=os.read(self.p.stdout.fileno(),min(65536,MAX_RESULT+1-len(raw)));require(chunk,'Native exited before responding','worker_failure');raw+=chunk
   require(len(raw)<=MAX_RESULT,'Native response exceeds bound','capacity')
  require(raw.count(b'\n')==1,'Unexpected native response framing','worker_failure');reply=decode(raw,MAX_RESULT);require(reply['id']==self.serial,'Native response identity mismatch','worker_failure')
  if not reply['ok']:
   error=reply['error'];raise Refusal(error['status'],error.get('message','Native refusal'),error.get('entity_id',''))
  return reply['result']
 def solve(self,path):
  model=decode(Path(path).read_bytes())
  if model.get('profile') in ('frame_3d','shell_3d','assembly_3d'):return self.call('spatial_solve',dict(path=str(path)))
  self.call('apply_model',dict(path=str(path),expected_revision=self.revision));self.revision+=1
  return self.call('solve_static',dict(expected_revision=self.revision))
 def close(self):
  if self.p.poll() is None:
   self.p.stdin.close()
   try:self.p.wait(timeout=5)
   except subprocess.TimeoutExpired:
    self.p.terminate()
    try:self.p.wait(timeout=5)
    except subprocess.TimeoutExpired:self.p.kill();self.p.wait(timeout=5)
  self.p.stdout.close()
 def __enter__(self):return self
 def __exit__(self,*args):self.close()
