"""Fresh full assembly execution through each real external entry point."""
import argparse,copy,json,shutil,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import decode,encode,MAX_RESULT
from ss4.storage import Workspace
from ss9.assembly_reader import read
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--fixtures',type=Path,required=True);p.add_argument('--scratch',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();shutil.copytree(a.fixtures,a.scratch)
original=decode((a.scratch/'assembly.json').read_bytes());base=[sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.scratch),'--native',str(a.binary),'--thermal-native',str(a.thermal_native)];checks=0;first=None
for mode in ['cli','agent','mcp','worker']:
 rid='fresh-'+mode;q=copy.deepcopy(original);q['request_id']=rid;path=rid+'.json';(a.scratch/path).write_bytes(encode(q));assert not (a.scratch/'thermal_runs'/rid).exists();checks+=1
 args=dict(path=path)
 if mode=='cli':result=decode(subprocess.check_output(base+['run_thermal_history','--arguments',json.dumps(args)]),MAX_RESULT)
 elif mode=='agent':
  reply=decode(subprocess.check_output(base+['agent-stdio'],input=encode(dict(id=1,command='run_thermal_history',arguments=args))),MAX_RESULT);assert reply['ok'];result=reply['result']
 elif mode=='mcp':
  messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='cp4-fresh',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_thermal_history',arguments=args))]
  replies=[decode(x,MAX_RESULT) for x in subprocess.check_output(base+['mcp-stdio'],input=b''.join(encode(x) for x in messages)).splitlines()];result=replies[-1]['result']['structuredContent']
 else:result=decode(subprocess.check_output([sys.executable,'-B',str(ROOT/'tools/structural_worker.py'),'--workspace',str(a.scratch),'--native',str(a.binary),'--thermal-native',str(a.thermal_native),'--thermal-history',path]),MAX_RESULT)
 assert result['status']=='completed' and len(result['snapshots'])==4;checks+=1
 assert read(Workspace(a.scratch),rid)==result;checks+=1
 if first is None:first=result['snapshots']
 assert result['snapshots']==first;checks+=1
 assert (a.scratch/'thermal_runs'/rid/'READY').is_file();checks+=1
 assert not list(a.scratch.glob('.thermal-assembly-*'));checks+=1
 assert decode(subprocess.check_output(base+['run_thermal_history','--arguments',json.dumps(args)]),MAX_RESULT)==result;checks+=1
out=dict(status='passed',checks=checks,modes=['cli','agent','mcp','worker'],fresh_runs=4,static_cases_per_run=4,exact_snapshot_parity=True,sealed_readback_and_retry=True);a.output.write_bytes(encode(out));print('Fresh external assembly execution PASS',checks)
