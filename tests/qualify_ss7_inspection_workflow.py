"""Actual native/worker/agent/MCP/offline selected-time field parity."""
import argparse,json,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import encode,decode
from ss4.dispatch import Workbench
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();checks=0

def check(v,msg):
 global checks
 checks+=1;assert v,msg
app=Workbench(a.workspace,a.binary);workbench=str(a.binary.parent/'structural_sim_workbench')
for kind in ['frame','membrane','plate']:
 request=decode((a.workspace/(kind+'.json')).read_bytes());rid=request['request_id'];args=dict(request_id=rid,attempt_id='initial',tick=80);saved=app.execute('read_dynamic_inspection',args)
 with NativeSession(a.binary,a.workspace) as s:
  s.call('dynamic_open',dict(path=request['model_path'],expected_tick=0,**request['config']));s.call('dynamic_advance',dict(expected_tick=0,ticks=64));s.call('dynamic_advance',dict(expected_tick=64,ticks=16));native=s.call('dynamic_read',dict(expected_tick=80,inspection=True));check(native['checkpoint']['state']==saved['state'] and native['inspection']==saved['inspection'],'Actual native/worker field parity')
 calls=[('read_dynamic_inspection',args),('read_dynamic_history',dict(request_id=rid,attempt_id='initial')),('read_dynamic_region',dict(**args,panel_id='' if kind=='frame' else 'panel',quantity='stress_pa',component=0,bounds=[-100,-100,100,100]))]
 for command,arguments in calls:
  expected=app.execute(command,arguments);cli=subprocess.check_output([workbench,'--workspace',str(a.workspace),command,'--arguments',json.dumps(arguments)]);check(decode(cli,32*1024*1024)==expected,'Actual inspection CLI parity')
  packets=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS7',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list'),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name=command,arguments=arguments))];proc=subprocess.run([workbench,'--workspace',str(a.workspace),'mcp-stdio'],input=b''.join(encode(x) for x in packets),capture_output=True,check=True);out=[decode(line,64*1024*1024) for line in proc.stdout.splitlines()];check(out[2]['result']['structuredContent']==expected,'Actual inspection MCP parity');check(next(t for t in out[1]['result']['tools'] if t['name']==command)['annotations']['readOnlyHint'],'Inspection tool read-only annotation')
  proc=subprocess.run([workbench,'--workspace',str(a.workspace),'agent-stdio'],input=encode(dict(id=1,command=command,arguments=arguments)),capture_output=True,check=True);check(decode(proc.stdout,32*1024*1024)['result']==expected,'Actual inspection agent parity')
 offline=decode(subprocess.check_output([str(a.binary.parent/'structural_sim_reader'),'--workspace',str(a.workspace),'--request-id',rid,'--dynamic','--tick','80']));check(offline==saved,'Actual independent selected-tick reader parity')
a.output.write_bytes(encode(dict(status='pass',checks=checks,native=identity(a.binary),profiles=3,ss7_qualified=False)));print('SS7 inspection workflow',checks,'checks PASS')
