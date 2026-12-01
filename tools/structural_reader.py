#!/usr/bin/env python3
"""Independent result reader: no native solver, source model or reference tool required."""
import argparse
import sys
from ss4.contracts import Refusal,encode
from ss4.storage import Workspace
from ss4.results import read_run,read_case
from ss4.inspection import inspection_bundle,model_bundle

def main():
 p=argparse.ArgumentParser();p.add_argument('--workspace',required=True);mode=p.add_mutually_exclusive_group(required=True);mode.add_argument('--request-id');mode.add_argument('--model-path');mode.add_argument('--scene-import');mode.add_argument('--scene-overlay');mode.add_argument('--thermal-history');mode.add_argument('--thermal-plastic-history');mode.add_argument('--experiment-sweep');p.add_argument('--dynamic',action='store_true');p.add_argument('--history',action='store_true');p.add_argument('--tick',type=int);p.add_argument('--attempt-id',default='initial');p.add_argument('--segment-index',type=int);p.add_argument('--native');p.add_argument('--case-id');p.add_argument('--inspection-bundle',action='store_true');a=p.parse_args()
 if a.model_path and not a.native:p.error('--model-path requires --native for descriptor validation')
 if a.inspection_bundle and not a.case_id:p.error('--inspection-bundle requires --case-id')
 try:
  ws=Workspace(a.workspace);
  if a.experiment_sweep:
   from ss4.serviceability import read
   sys.stdout.buffer.write(encode(read(ws,a.experiment_sweep)));return 0
  if a.thermal_plastic_history:
   from ss9.plastic_history import read
   sys.stdout.buffer.write(encode(read(ws,a.thermal_plastic_history)));return 0
  if a.thermal_history:
   from ss9.history import read
   sys.stdout.buffer.write(encode(read(ws,a.thermal_history)));return 0
  if a.scene_import or a.scene_overlay:
   from ss8.imports import read as read_import
   from ss8.overlay import read_overlay
   result=read_import(ws,a.scene_import) if a.scene_import else read_overlay(ws,a.scene_overlay);sys.stdout.buffer.write(encode(result));return 0
  if a.dynamic:
   from ss7.reader import read_attempt,read_segment
   from ss7.inspection import history,inspect
   if a.history or a.tick is not None:
    result=history(ws,a.request_id,a.attempt_id) if a.history else inspect(ws,a.request_id,a.attempt_id,a.tick);sys.stdout.buffer.write(encode(result));return 0
   result=read_attempt(ws,a.request_id,a.attempt_id) if a.segment_index is None else read_segment(ws,a.request_id,a.attempt_id,a.segment_index);sys.stdout.buffer.write(encode(result));return 0
  result=model_bundle(ws,a.model_path,a.native) if a.model_path and a.native else inspection_bundle(ws,a.request_id,a.case_id) if a.inspection_bundle and a.case_id else read_case(ws,a.request_id,a.case_id)[0] if a.case_id else read_run(ws,a.request_id);sys.stdout.buffer.write(encode(result));return 0
 except Refusal as e:sys.stderr.buffer.write(encode(e.json()));return 2
 except (OSError,KeyError,TypeError,ValueError):sys.stderr.buffer.write(encode(dict(status='corrupt_result',message='Malformed/inaccessible saved artifacts')));return 2
if __name__=='__main__':raise SystemExit(main())
