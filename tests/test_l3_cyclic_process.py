"""Real companion descendants must not outlive the cyclic native call."""
import argparse,pathlib,sys,time
r=pathlib.Path(__file__).resolve().parents[1];sys.path.insert(0,str(r/'tools'))
from cyclic_frame.lifecycle import native_run
from ss4.contracts import Refusal
p=argparse.ArgumentParser();p.add_argument('--output',type=pathlib.Path,required=True);p.add_argument('--reproduce',action='store_true');a=p.parse_args();a.output=a.output.resolve();a.output.mkdir(parents=True,exist_ok=True)
for cancel in ([False] if a.reproduce else [False,True]):
 root=a.output/str(cancel);root.mkdir();marker=root/'escaped';ready=root/'ready';script=root/'companion';script.write_text('#!/usr/bin/env python3\nimport os,time,signal,pathlib,json\nsignal.signal(signal.SIGTERM,signal.SIG_IGN)\nif os.fork()==0:\n time.sleep('+('6' if cancel else '.4')+')\n pathlib.Path('+repr(str(marker))+').write_text("escaped")\n os._exit(0)\npathlib.Path('+repr(str(ready))+').write_text("ready")\n'+('time.sleep(30)\n' if cancel else 'print("{}")\n'));script.chmod(0o700)
 def cancelled():
  return cancel and ready.exists()
 try:result=native_run(script,{}, {},root,cancelled,timeout_s=10);assert not cancel and result=={}
 except Refusal as ex:assert cancel and ex.status=='cancelled'
 time.sleep(.6)
 if a.reproduce:assert marker.exists();print('REPRODUCED cyclic native descendant writes after parent completion')
 else:assert not marker.exists();print('PASS cyclic real descendant cleanup; cancellation='+str(cancel))
