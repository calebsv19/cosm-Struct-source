"""Bounded stdio MCP and agent protocol over the same workbench dispatcher."""
import json
import sys
from .contracts import Refusal,decode,encode,MAX_INPUT,closed,require
from .dispatch import COMMANDS

WRITES={'author_cyclic_frame','run_cyclic_frame','author_thermal_plastic_history','run_thermal_plastic_history','record_vibration_experiment','record_surface_sweep','record_experiment_sweep','author_experiment','thermal_view_command','run_thermal_history','import_scene','map_scene_result','author_model','run_study','cancel_run','recover_run_lock','run_dynamic','resume_dynamic','cancel_dynamic','recover_dynamic_lock'}
def catalog():
 properties={'path':dict(type='string',minLength=1),'request_id':dict(type='string',pattern='^[A-Za-z0-9_-]{1,47}$'),'case_id':dict(type='string',pattern='^[A-Za-z0-9_-]{1,47}$'),'model':dict(type='object')}
 properties.update(session_id=dict(type='string',pattern='^[A-Za-z0-9_-]{1,47}$'),comparison_id=dict(type='string',pattern='^[A-Za-z0-9_-]{1,47}$'),expected_revision=dict(type='integer',minimum=0,maximum=9007199254740991),content_sha256=dict(type='string',pattern='^[0-9a-f]{64}$'),command=dict(type='object'))
 properties['case_index']=dict(type='integer',minimum=0,maximum=63)
 properties['mapping']=dict(type='object')
 properties.update(scene=dict(type='object'),force_n=dict(type='number',minimum=0,maximum=1000000),position=dict(type='number',minimum=0,maximum=1),samples=dict(type='integer',minimum=2,maximum=101))
 properties.update(x=dict(type='number',minimum=0,maximum=1),y=dict(type='number',minimum=0,maximum=1),points=dict(type='array',minItems=1,maxItems=101,items=dict(type='object',additionalProperties=False,required=['x','y'],properties={k:dict(type='number',minimum=0,maximum=1) for k in ['x','y']})))
 properties['history']=dict(type='array',minItems=1,maxItems=64,items=dict(anyOf=[dict(type='number',minimum=0),dict(type='string',enum=['release'])]))
 properties['strains']=dict(type='array',minItems=1,maxItems=64,items=dict(type='number',minimum=0,maximum=.01))
 properties['factors']=dict(type='array',minItems=1,maxItems=64,items=dict(type='number'))
 properties['commands']=dict(type='array',minItems=1,maxItems=64,items=dict(type='object',additionalProperties=False,required=['force_n','temperature_c','gradient_k'],properties={k:dict(type='number') for k in ['force_n','temperature_c','gradient_k']}))
 properties['sample']=dict(type='integer',minimum=0,maximum=1000)
 properties['sample_index']=dict(type='integer',minimum=0,maximum=200)
 properties['coarse_request_id']=properties['request_id']
 properties['fine_request_id']=properties['request_id']
 properties['slack_native']=dict(type='string',minLength=1)
 properties['gravity_native']=dict(type='string',minLength=1)
 properties['tick']=dict(type='integer',minimum=0,maximum=16384)
 properties.update(attempt_id=dict(type='string',pattern='^[A-Za-z0-9_-]{1,47}$'),source_attempt=dict(type='string',pattern='^[A-Za-z0-9_-]{1,47}$'),checkpoint_sha256=dict(type='string',pattern='^[0-9a-f]{64}$'),segment_index=dict(type='integer',minimum=0,maximum=4095))
 properties.update(panel_id=dict(type='string',pattern='^[A-Za-z0-9_-]{1,47}$'),quantity=dict(type='string'),component=dict(type='integer',minimum=0,maximum=2),bounds=dict(type='array',minItems=4,maxItems=4,items=dict(type='number')))
 return [dict(name=name,description='Structural study '+name.replace('_',' ')+'.',inputSchema=dict(type='object',additionalProperties=False,required=list(keys),properties={k:(dict(type='string',maxLength=47) if name=='read_dynamic_region' and k=='panel_id' else properties[k]) for k in keys}),annotations=dict(readOnlyHint=name not in WRITES,destructiveHint=False,openWorldHint=False)) for name,keys in COMMANDS.items()]

def serve(workbench,mcp=False):
 started=False;ready=False
 while True:
  raw=sys.stdin.buffer.readline(MAX_INPUT+2)
  if not raw:break
  too_long=len(raw)>MAX_INPUT
  if too_long and not raw.endswith(b'\n'):
   while raw and not raw.endswith(b'\n'):raw=sys.stdin.buffer.readline(MAX_INPUT+2)
  request=None;id_=None;code=-32700
  try:
   require(not too_long,'Request exceeds input bound','capacity');request=decode(raw);code=-32600
   if mcp:
    closed(request,('jsonrpc','method'),('id','params'));require(request['jsonrpc']=='2.0','Invalid JSON-RPC');id_=request.get('id');method=request['method'];require(isinstance(method,str),'Invalid method');params=request.get('params',{})
    if id_ is None:
     if method=='notifications/initialized' and started and params=={}:ready=True
     continue
    require(type(id_) is int and 0<=id_<=9007199254740991 or isinstance(id_,str) and 0<len(id_)<=256,'Invalid request identity');code=-32602
    if method=='initialize':
     closed(params,('protocolVersion','capabilities','clientInfo'));require(not started and params['protocolVersion']=='2025-11-25','Unsupported/repeated initialize');require(isinstance(params['capabilities'],dict) and isinstance(params['clientInfo'],dict),'Invalid client');require(isinstance(params['clientInfo'].get('name'),str) and isinstance(params['clientInfo'].get('version'),str),'Missing client identity');started=True;result=dict(protocolVersion='2025-11-25',capabilities=dict(tools=dict(listChanged=False)),serverInfo=dict(name='structural_sim_workbench',version='0.1.0'))
    elif method=='ping':require(params=={},'Invalid ping');result={}
    else:
     require(ready,'Initialize and initialized notification required')
     if method=='tools/list':require(params=={},'Invalid list params');result=dict(tools=catalog())
     elif method=='tools/call':
      closed(params,('name','arguments'))
      try:payload=workbench.execute(params['name'],params['arguments']);error=False
      except Refusal as e:payload=e.json();error=True
      result=dict(isError=error,structuredContent=payload,content=[dict(type='text',text=json.dumps(payload,allow_nan=False))])
     else:code=-32601;raise Refusal('unsupported','Unknown RPC method')
    reply=dict(jsonrpc='2.0',id=id_,result=result)
   else:
    closed(request,('id','command','arguments'));id_=request['id'];result=workbench.execute(request['command'],request['arguments']);reply=dict(id=id_,ok=True,result=result)
  except (Refusal,OSError,KeyError,TypeError,ValueError) as e:
   payload=e.json() if isinstance(e,Refusal) else dict(status='invalid_argument',message='Malformed request or inaccessible artifact',entity_id='')
   reply=dict(jsonrpc='2.0',id=id_,error=dict(code=code,message=payload['message'],data=payload)) if mcp else dict(id=id_,ok=False,error=payload)
  sys.stdout.buffer.write(encode(reply));sys.stdout.buffer.flush()
