#!/usr/bin/env python3
"""One local study attempt, same dispatcher/native session as CLI and MCP."""
import argparse
import signal
import sys
from pathlib import Path
from ss4.contracts import Refusal,encode
from ss4.dispatch import Workbench

def main():
 p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--native',type=Path,required=True);mode=p.add_mutually_exclusive_group(required=True);mode.add_argument('--study');mode.add_argument('--thermal-history');p.add_argument('--thermal-native',type=Path);mode.add_argument('--dynamic');mode.add_argument('--resume');p.add_argument('--source-attempt');p.add_argument('--checkpoint-sha256');p.add_argument('--attempt-id');p.add_argument('--announce-ready',action='store_true');a=p.parse_args();cancelled=False
 def stop(*_):
  nonlocal cancelled;cancelled=True
 signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
 try:
  app=Workbench(a.workspace,a.native,a.thermal_native);app.cancelled=lambda:cancelled;
  if a.announce_ready:sys.stdout.buffer.write(encode(dict(worker_ready=True)));sys.stdout.buffer.flush()
  result=app.execute('resume_dynamic',dict(request_id=a.resume,source_attempt=a.source_attempt,checkpoint_sha256=a.checkpoint_sha256,attempt_id=a.attempt_id)) if a.resume else app.execute('run_thermal_history',dict(path=a.thermal_history)) if a.thermal_history else app.execute('run_dynamic',dict(path=a.dynamic)) if a.dynamic else app.execute('run_study',dict(path=a.study));sys.stdout.buffer.write(encode(result));return 0 if result['status']=='completed' else 4
 except Refusal as e:sys.stderr.buffer.write(encode(e.json()));return 2
 except (OSError,KeyError,TypeError,ValueError):sys.stderr.buffer.write(encode(dict(status='worker_failure',message='Malformed input or inaccessible artifact')));return 2
if __name__=='__main__':raise SystemExit(main())
