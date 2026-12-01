"""Sealed loaded records remain independently readable without a native solver."""
import argparse,copy,json,sys
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from loaded_braced_assembly import read_record
from braced_frame_assembly import encoded
from ss4.contracts import Refusal
p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);checks=0
def check(v,label):
 global checks
 checks+=1
 assert v,label
records=list(a.workspace.glob('*-result.json'));check(len(records)==12,'Twelve selected histories retained')
with patch('subprocess.run',side_effect=AssertionError('Offline read invoked native solver')):
 for path in records:
  record=read_record(a.workspace,path.name[:-12]);result=record['result']
  check(result['status']=='completed' and result['completed_ticks']==2000,'Completed physical ticks')
  check(result['equilibrium_force_residual_n']<=1e-7 and result['equilibrium_moment_residual_nm']<=1e-7,'Held equilibrium admission retained')
  check(len(result['samples'])==201,'Retained sample grid')
  check(result['maximum_energy_defect_j']<1e-8,'Incremental energy ledger')
 # A record alone includes its exact model/request bytes and provenance.
 source=records[0];target=a.output/'isolated-result.json';target.write_bytes(source.read_bytes())
 check(read_record(a.output,'isolated')['result']['completed_ticks']==2000,'Offline read needs no source model/native')
 bad=json.loads(target.read_text());bad['result']['peak_incremental_translation_m']+=1
 target.write_bytes(encoded(bad))
 try:read_record(a.output,'isolated')
 except Refusal:check(True,'Tampered results refuse readback')
 else:raise AssertionError('Tampered result admitted')
target.unlink();(a.output/'result.json').write_bytes(encoded(dict(passed=True,checks=checks,solver_disabled=True)));print('Passed',checks)
