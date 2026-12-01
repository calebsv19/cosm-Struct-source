#!/usr/bin/env python3
"""Solver-free frozen spatial viewer ingress. Source receipt readers own admission."""
import argparse,sys
from ss4.storage import Workspace
from ss4.contracts import encode,Refusal,require
from ss8.viewer import bundle
p=argparse.ArgumentParser();p.add_argument('--workspace',required=True);p.add_argument('--request-id',default='');p.add_argument('--case-id');p.add_argument('--attempt-id');p.add_argument('--scene-overlay');p.add_argument('--thermal-compare');p.add_argument('--thermal-history');p.add_argument('--thermal-sample',type=int);p.add_argument('--thermal-case',type=int);a=p.parse_args()
if a.thermal_history and (a.request_id or a.case_id or a.attempt_id or a.scene_overlay):p.error('Thermal inspection cannot combine study modes')
if a.thermal_compare and not a.thermal_history:p.error('--thermal-compare requires --thermal-history')
if a.thermal_sample is not None and not a.thermal_history:p.error('--thermal-sample requires --thermal-history')
if a.thermal_case is not None and (not a.thermal_history or a.thermal_sample is not None):p.error('--thermal-case requires a thermal history and excludes --thermal-sample')
try:
 if a.thermal_history:
  from ss9.inspection import bundle as thermal_bundle
  result=thermal_bundle(Workspace(a.workspace),a.thermal_history,a.thermal_compare)
  if a.thermal_case is not None:
   require(result.get('time_identity')=='assembly_case','--thermal-case requires an assembly','unsupported')
   require(any(f['thermal_sample']['case_index']==a.thermal_case for f in result['frames']),'Case is not retained','not_found')
   result['initial_case']=a.thermal_case
  if a.thermal_sample is not None:
   require(result.get('time_identity')!='assembly_case','Use --thermal-case for assembly navigation','unsupported')
   require(any(f['thermal_sample']['sample']==a.thermal_sample for f in result['frames']),'Sample is not retained','not_found')
   result['initial_sample']=a.thermal_sample
 else:result=bundle(Workspace(a.workspace),a.request_id,a.case_id,a.attempt_id,a.scene_overlay)
 sys.stdout.buffer.write(encode(result))
except Refusal as e:sys.stderr.buffer.write(encode(e.json()));raise SystemExit(2)
except (OSError,ValueError,TypeError,KeyError):sys.stderr.buffer.write(encode(dict(status='invalid_input',message='Malformed/unavailable frozen spatial input')));raise SystemExit(2)
