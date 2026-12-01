#!/usr/bin/env python3
"""Run or read a saved elastic vibration through the ordinary workbench."""
import argparse,json,sys
from pathlib import Path
from ss4.contracts import Refusal,decode
from ss4.dispatch import Workbench
from ss4.elastic_vibration_experiments import read
from ss4.storage import Workspace

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--native',type=Path);p.add_argument('--request-id',required=True);p.add_argument('command',choices=['run','read']);p.add_argument('scene',type=Path,nargs='?');a=p.parse_args()
 try:
  if a.command=='read':result=read(Workspace(a.workspace),a.request_id)
  else:
   if a.native is None or a.scene is None:p.error('run requires --native and a scene JSON file')
   scene=decode(a.scene.read_bytes());app=Workbench(a.workspace,a.native);path='experiments/'+a.request_id+'.json';app.execute('author_experiment',dict(path=path,scene=scene,request_id=a.request_id));result=app.execute('record_vibration_experiment',dict(path=path,request_id=a.request_id))
  summary=dict(request_id=a.request_id,status=result['status'],completed_ticks=result['completed_ticks'],peak_incremental_translation_mm=result['summary']['peak_incremental_nodal_translation_m']*1000,peak_node=result['summary']['peak_node'],peak_time_s=result['summary']['peak_time_s'],peak_fiber_stress_mpa=result['summary']['peak_absolute_fiber_stress_pa']/1e6,result_path=str(a.workspace.resolve()/'elastic_vibration_runs'/f'{a.request_id}.json'),provenance=result['provenance'])
  if 'stop' in result:summary['stop']=result['stop']
  print(json.dumps(summary,indent=2));return 0 if result['status']=='completed' else 3
 except (Refusal,OSError) as e:
  print(json.dumps(e.json() if isinstance(e,Refusal) else dict(status='io_error',message=str(e))),file=sys.stderr);return 2
if __name__=='__main__':raise SystemExit(main())
