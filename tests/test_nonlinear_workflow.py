"""Native stopped-state/initial envelope and solver-disabled sealed readback."""
import argparse,copy,json,sys
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from nonlinear_braced_assembly import model,excitation,execute,identity,read_record,encoded,Workspace,digest
from ss4.contracts import Refusal
p=argparse.ArgumentParser();p.add_argument('--native',type=Path,required=True);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);checks=0
def check(v,label):
 global checks
 checks+=1
 assert v,label
paths=sorted(a.workspace.glob('*-result.json'));check(len(paths)==8,'Eight retained histories')
with patch('subprocess.run',side_effect=AssertionError('Offline read invoked solver')):
 for path in paths:
  result=read_record(a.workspace,path.name[:-12])['result'];check(result['status']=='completed','Completed sealed record');check(len(result['samples'])==101,'Sample bound');check(result['final']['tick']==result['completed_ticks'],'Actual final state')
 isolated=a.output/'isolated-result.json';isolated.write_bytes(paths[0].read_bytes());check(read_record(a.output,'isolated')['result']['status']=='completed','Record independent of model/runtime')
 bad=json.loads(isolated.read_text());bad['result']['final']['strain_energy_j']+=1;isolated.write_bytes(encoded(bad))
 try:read_record(a.output,'isolated')
 except Refusal:check(True,'Tamper rejected')
 else:raise AssertionError('Tamper admitted')
 isolated.unlink()
scene,masses=model('soft',200,'vertical',True);request=dict(excitation=[0.]*(3*len(scene['nodes'])),masses=masses,dt_s=.001,steps=2,sample_every=1)
held,code=execute(a.native,scene,request);check(code==0,'Stationary held state runs');initial=held['samples'][0];peak=max(f['max_end_stress_pa'] for f in initial['members']);check(abs(held['peak_member_end_stress_pa']-peak)<1e-6,'Initial held field included in all-tick peak');check(held['peak_incremental_translation_m']==0,'Stationary held state at rest')
request.update(excitation=excitation(scene,1e6),steps=500,sample_every=10);stopped,code=execute(a.native,scene,request);check(code==3 and stopped['status']=='stopped','Oversized native history stops');check(stopped['completed_ticks']>0 and stopped['attempted_tick']==stopped['completed_ticks']+1,'Stopped attempted/accepted ticks');check(stopped['final']['tick']==stopped['completed_ticks'] and bool(stopped['diagnostic']),'Actual last state and diagnostic retained')
record=dict(scene_sha256=digest(encoded(scene)),request_sha256=digest(encoded(request)),model_text=encoded(scene).decode(),request_text=encoded(request).decode(),native=identity(a.native),result=stopped);record['content_sha256']=digest(encoded(record));Workspace(a.output).publish('stopped-result.json',encoded(record));check(read_record(a.output,'stopped')['result']['status']=='stopped','Stopped sealed readback')
(a.output/'result.json').write_bytes(encoded(dict(passed=True,checks=checks,solver_disabled_read=True,stopped_at_tick=stopped['completed_ticks'],attempted_tick=stopped['attempted_tick'],diagnostic=stopped['diagnostic'])));print('Passed',checks)
