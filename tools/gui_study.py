#!/usr/bin/env python3
"""GUI process adapter; numerical/receipt/worker behavior belongs to SS4.
No render callbacks here. Input paths and saved artifacts use Workspace admission.
"""
import argparse,os,signal,sys
from pathlib import Path
from ss4.contracts import decode,encode,digest,study,require,Refusal
from ss4.dispatch import Workbench

def main():
 p=argparse.ArgumentParser();p.add_argument('--workspace',required=True);p.add_argument('--native',required=True);p.add_argument('--operation',choices=['validate','run','read','model'],required=True);p.add_argument('--subject',required=True);p.add_argument('--sha256',default='');a=p.parse_args()
 def stop(*_):raise Refusal('cancelled','Inspection/validation cancelled')
 signal.signal(signal.SIGTERM,stop)
 try:
  app=Workbench(a.workspace,a.native)
  if a.operation=='read':out=app.execute('read_study_inspection',dict(request_id=a.subject))
  elif a.operation=='model':out=app.execute('inspect_model_bundle',dict(path=a.subject))
  else:
   raw=app.ws.read(a.subject);spec=study(decode(raw))
   if a.operation=='validate':
    validation=app.execute('validate_study',dict(path=a.subject));out=dict(schema='structural_sim_gui_validation_v1',study_sha256=digest(raw),request=spec,validation=validation)
   else:
    require(digest(raw)==a.sha256,'Study changed after validation; validate again','input_changed')
    # The worker receives these exact reviewed bytes, never a later mutable study file.
    app.ws.directory('gui_requests');path=f"gui_requests/{spec['request_id']}-{a.sha256}.json";app.ws.ensure(path,raw)
    worker=Path(__file__).with_name('structural_worker.py')
    os.execvp(sys.executable,[sys.executable,'-B',str(worker),'--workspace',str(app.ws.root),'--native',a.native,'--study',path,'--announce-ready'])
  sys.stdout.buffer.write(encode(out));return 0
 except Refusal as e:sys.stderr.buffer.write(encode(e.json()));return 2
 except (OSError,ValueError,KeyError,TypeError):sys.stderr.buffer.write(encode(dict(status='adapter_failure',message='Malformed/inaccessible study')));return 2
if __name__=='__main__':raise SystemExit(main())
