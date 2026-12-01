"""Actual selected native session through CLI, agent and MCP; no solver executable."""
import argparse,gzip,json,os,shutil,subprocess,sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ss4.contracts import encode,decode
p=argparse.ArgumentParser();p.add_argument('--gui',type=Path,required=True);p.add_argument('--studies',type=Path,required=True);p.add_argument('--scratch',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--hold',type=float,default=0);a=p.parse_args();root=Path(__file__).resolve().parents[1];a.scratch.mkdir();ws=a.scratch/'workspace';ws.mkdir();shutil.copytree(a.studies/'thermal_runs',ws/'thermal_runs');state_root=a.scratch/'display';native_readback=a.scratch/'native.json';checks=0

def check(x):
 global checks
 assert x;checks+=1
base=[sys.executable,'-B',str(root/'tools/structural_workbench.py'),'--workspace',str(ws),'--native','/no-solver-required']
def cli(name,args):return decode(subprocess.check_output(base+[name,'--arguments',json.dumps(args)]))
def read():return cli('read_thermal_session',dict(session_id='proof'))
def send(rid,op,**overrides):
 s=read();args=dict(session_id='proof',request_id=rid,expected_revision=s['revision'],content_sha256=s['content_sha256'],command=op);args.update(overrides);return args,cli('thermal_view_command',args)
log=(a.scratch/'native.log').open('wb');proc=subprocess.Popen([str(a.gui),'--workspace',str(ws),'--thermal-history','assembly-entry','--thermal-compare','assembly-compare','--inspection-session','proof','--state-root',str(state_root),'--frames','1000000','--readback',str(native_readback)],stdout=log,stderr=log)
try:
 deadline=time.monotonic()+30
 while not (ws/'inspection_sessions/proof/state.json').exists():
  assert proc.poll() is None,'Native exited before admission'
  assert time.monotonic()<deadline,'Native session did not open'
  time.sleep(.1)
 initial=read();check(initial['active']);check(initial['display']['quantity']=='temperature_k')
 _,reply=send('sample40',dict(operation='case',value=2));check(reply['status']=='applied');check(reply['display']['case_index']==2)
 _,reply=send('field',dict(operation='quantity',value='axial_stress_pa'));check(reply['status']=='applied')
 cell=json.loads((ws/'thermal_runs/assembly-entry/map.json').read_bytes())[0]['cell_id']
 args,reply=send('cell',dict(operation='cell',value=cell));check(reply['status']=='applied');check(reply['linked']['cells'][0]['cell_id']==cell)
 check(cli('thermal_view_command',args)==reply)
 conflict=dict(args,command=dict(operation='case',value=0));check(subprocess.run(base+['thermal_view_command','--arguments',json.dumps(conflict)],capture_output=True).returncode==2)
 invalid_revision=dict(args,request_id='bool-revision',expected_revision=True);check(subprocess.run(base+['thermal_view_command','--arguments',json.dumps(invalid_revision)],capture_output=True).returncode==2)
 # Actual agent transport on the same running owner.
 s=read();args=dict(session_id='proof',request_id='compare',expected_revision=s['revision'],content_sha256=s['content_sha256'],command=dict(operation='comparison',value=True))
 response=decode(subprocess.check_output(base+['agent-stdio'],input=encode(dict(id=1,command='thermal_view_command',arguments=args))))
 check(response['ok'] and response['result']['status']=='applied');check(response['result']['display']['active_study']=='assembly-compare')
 # Actual MCP control and read on the same running owner.
 s=read();args=dict(session_id='proof',request_id='temperature',expected_revision=s['revision'],content_sha256=s['content_sha256'],command=dict(operation='quantity',value='temperature_k'))
 messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='cp3-live',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='thermal_view_command',arguments=args)),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='read_thermal_session',arguments=dict(session_id='proof')))]
 replies=[decode(x) for x in subprocess.check_output(base+['mcp-stdio'],input=b''.join(encode(x) for x in messages)).splitlines()];check(replies[1]['result']['structuredContent']['status']=='applied');check(replies[2]['result']['structuredContent']['display']==read()['display'])
 before=read()['display'];_,bad=send('stale',dict(operation='case',value=0),expected_revision=0);check(bad['status']=='refused');check(read()['display']==before)
 _,bad=send('wronghash',dict(operation='case',value=0),content_sha256='0'*64);check(bad['status']=='refused');check(read()['display']==before)
 _,bad=send('invalid',dict(operation='quantity',value='not-a-field'));check(bad['status']=='refused');check(read()['display']==before)
 _,bound=send('typed-boolean',dict(operation='axes',value=True));check(bound['status']=='applied')
 s=read();typed=dict(session_id='proof',request_id='typed-boolean',expected_revision=bound['request']['expected_revision'],content_sha256=s['content_sha256'],command=dict(operation='axes',value=1));check(subprocess.run(base+['thermal_view_command','--arguments',json.dumps(typed)],capture_output=True).returncode==2)
 float_args,bound=send('typed-float',dict(operation='magnification',value=1.0));check(cli('thermal_view_command',float_args)==bound);typed=dict(float_args,command=dict(operation='magnification',value=1));check(subprocess.run(base+['thermal_view_command','--arguments',json.dumps(typed)],capture_output=True).returncode==2)
 check(read()['active_provenance']['request_id']=='assembly-compare')
 _,neutral=send('unheated',dict(operation='parent_member',value='brace'));check(neutral['status']=='applied');check(neutral['linked']['member_classification']['mode']=='mechanical_only');check('temperature_k' not in neutral['linked']['selected']['fields'])
 _,source=send('source',dict(operation='source',value='cool'));check(source['status']=='applied');check(source['linked']['cells'][0]['source_sample']==80);check(len(source['linked']['source_cells'])==4)
 before=read()['display']
 for i,value in enumerate([None,False,True,0,[],{},'', 'unknown-source']):
  _,invalid=send('invalid-source-'+str(i),dict(operation='source',value=value));check(invalid['status']=='refused');check(read()['display']==before)
 _,wrong=send('wrong-time-kind',dict(operation='sample',value=2));check(wrong['status']=='refused')
 _,reply=send('magnify',dict(operation='magnification',value=200));check(reply['status']=='applied')
 if a.hold:time.sleep(a.hold)
 _,reply=send('close',dict(operation='close'));check(reply['status']=='applied');check(proc.wait(timeout=30)==0);check(not read()['active']);check(subprocess.run(base+['thermal_view_command','--arguments',json.dumps(dict(args,request_id='after-close'))],capture_output=True).returncode==2);check(state_root.joinpath('thermal-display.json').exists())
 saved=json.loads(state_root.joinpath('thermal-display.json').read_bytes());check(saved['case_index']==2 and saved['comparison'] and saved['magnification']==200)
 # A second actual process restores durable display; it owns a fresh session identity.
 second=a.scratch/'reopened.json';proc=subprocess.Popen([str(a.gui),'--workspace',str(ws),'--thermal-history','assembly-entry','--thermal-compare','assembly-compare','--state-root',str(state_root),'--frames','4','--readback',str(second)],stdout=log,stderr=log);check(proc.wait(timeout=30)==0);reopened=json.loads(second.read_bytes());check(reopened['display']==saved)
 first=json.loads(native_readback.read_bytes());check(first['active_provenance']['request_id']=='assembly-compare');check(first['display']==saved);check(first['linked']['cells'][0]['source_id']=='cool');check(first['linked']['global_case']['case_index']==2)
 a.output.write_bytes(encode(dict(status='passed',checks=checks,session=read(),native_display=first['display'],reopened_display=reopened['display'],solver_used=False)))
 print('Native CLI/agent/MCP session + separate-process persistence PASS',checks)
finally:
 if proc.poll() is None:proc.terminate();proc.wait(timeout=10)
 log.close()
