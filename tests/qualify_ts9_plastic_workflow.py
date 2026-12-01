"""Stage3 CLI, agent/MCP author/preview/run/read, corruption and source-free reopen."""
import argparse,copy,json,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,decode,digest
from ss4.storage import Workspace
from ss9.plastic_examples import create
from ss9.plastic_history import read,run
from ss4.contracts import Refusal
from unittest.mock import patch
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True);work=a.output/'workspace';work.mkdir();create(work,a.thermal_native);checks=0
base=[sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(work),'--native',str(a.binary),'--thermal-native',str(a.thermal_native)]
def cli(op,args):
 global checks
 p=subprocess.run([*base,op,'--arguments',encode(args).decode()],capture_output=True);assert p.returncode==0,p.stderr;checks+=1;return decode(p.stdout,32*1024*1024)
mapping=decode((work/'loaded.json').read_bytes());mapping['request_id']='mcp-loaded'
requests=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='qualification',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list')]
for i,(op,args) in enumerate([('author_thermal_plastic_history',dict(path='mcp.json',mapping=mapping)),('preview_thermal_plastic_history',dict(path='mcp.json')),('run_thermal_plastic_history',dict(path='mcp.json')),('read_thermal_plastic_history',dict(request_id='mcp-loaded'))],3):requests.append(dict(jsonrpc='2.0',id=i,method='tools/call',params=dict(name=op,arguments=args)))
proc=subprocess.run([*base,'mcp-stdio'],input=b''.join(encode(r) for r in requests),capture_output=True);assert proc.returncode==0,proc.stderr;reply=[decode(row,32*1024*1024) for row in proc.stdout.splitlines()];assert len(reply)==6 and not any('error' in r for r in reply);checks+=1
catalog={t['name']:t for t in reply[1]['result']['tools']};assert not catalog['run_thermal_plastic_history']['annotations']['readOnlyHint'] and catalog['read_thermal_plastic_history']['annotations']['readOnlyHint'];checks+=1
for r in reply[2:]:assert not r['result']['isError'];checks+=1
expected=reply[-1]['result']['structuredContent'];assert expected==reply[-2]['result']['structuredContent'];checks+=1
assert cli('read_thermal_plastic_history',dict(request_id='mcp-loaded'))==expected;checks+=1
agent=subprocess.run([*base,'agent-stdio'],input=encode(dict(id='read',command='read_thermal_plastic_history',arguments=dict(request_id='mcp-loaded'))),capture_output=True);assert agent.returncode==0 and decode(agent.stdout,32*1024*1024)['result']==expected;checks+=1
reader=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_reader.py'),'--workspace',str(work),'--thermal-plastic-history','mcp-loaded'],capture_output=True);assert reader.returncode==0 and decode(reader.stdout,32*1024*1024)==expected;checks+=1
# Recover an interrupted immutable publication using the same identity/bytes.
recover=copy.deepcopy(mapping);recover['request_id']='recover';(work/'recover.json').write_bytes(encode(recover));ws=Workspace(work);original=ws.ensure;count=[0]
def interrupted(path,data):
 count[0]+=1
 if count[0]==3:raise Refusal('interrupted','Qualification interruption before READY')
 return original(path,data)
try:
 with patch.object(ws,'ensure',side_effect=interrupted):run(ws,a.binary,a.thermal_native,'recover.json')
except Refusal as e:assert e.status=='interrupted';checks+=1
else:raise AssertionError('Publication should interrupt')
try:read(ws,'recover')
except Refusal:checks+=1
else:raise AssertionError('Unsealed result should refuse')
recovered=run(ws,a.binary,a.thermal_native,'recover.json');assert recovered['frames']==expected['frames'];checks+=1

# Frozen readback works without original templates, Thermal data, or native executables.
for name in ['loaded-template.json','temperature-history.json','mcp.json']:(work/name).rename(work/(name+'.hidden'))
assert read(Workspace(work),'mcp-loaded')==expected;checks+=1
sealed=work/'thermal_plastic_runs/mcp-loaded/frozen.json';raw=sealed.read_bytes();sealed.write_bytes(raw+b' ')
failed=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_reader.py'),'--workspace',str(work),'--thermal-plastic-history','mcp-loaded'],capture_output=True);assert failed.returncode==2 and decode(failed.stderr)['status']=='corrupt_result';checks+=1;sealed.write_bytes(raw)
assert read(Workspace(work),'mcp-loaded')==expected;checks+=1
report=dict(status='passed',stage=3,checks=checks,commands=['author','preview','run','read'],transports=['CLI','MCP','agent-stdio','independent reader'],reopen='exact accepted frames, exact source times and provenance; no original sources or solver required');(a.output/'result.json').write_bytes(encode(report));print(json.dumps(report))
