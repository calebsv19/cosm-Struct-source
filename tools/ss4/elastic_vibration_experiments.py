"""Saved elastic vibration lifecycle. Mechanics and every-tick envelopes stay native."""
from pathlib import Path
import tempfile
from .contracts import closed,require,identifier,encode,decode,digest,HASH,MAX_RESULT
from .native import NativeSession
from .engine import host_identity

SCHEMA='structural_sim_elastic_vibration_experiment_v1'

def seal(payload):
 return dict(payload,content_sha256=digest(encode(payload)))

def read(ws,rid):
 identifier(rid);payload=decode(ws.read('elastic_vibration_runs/'+rid+'.json',MAX_RESULT),MAX_RESULT)
 require(isinstance(payload,dict) and payload.get('schema') in ('structural_sim_elastic_vibration_result_v1','structural_sim_elastic_vibration_result_v2') and payload.get('request_id')==rid,'Invalid recorded elastic vibration','corrupt_result')
 signature=payload.get('content_sha256');require(isinstance(signature,str) and HASH.fullmatch(signature),'Missing result seal','corrupt_result')
 body={k:v for k,v in payload.items() if k!='content_sha256'};require(digest(encode(body))==signature,'Recorded result changed','corrupt_result')
 require(isinstance(payload.get('scene_json'),str) and payload.get('scene_sha256')==digest(payload['scene_json'].encode()) and decode(payload['scene_json'].encode())==payload.get('scene'),'Recorded scene identity differs','corrupt_result')
 require(payload.get('status') in ('completed','stopped') and isinstance(payload.get('samples'),list) and 1<=len(payload['samples'])<=201,'Invalid recorded result state','corrupt_result')
 if payload['schema']=='structural_sim_elastic_vibration_result_v2':
  from .elastic_vibration_energy import validate_account
  validate_account(payload)
 return payload

def execute(app,command,args,raw,scene):
 require(command in ('author_experiment','validate_experiment','solve_vibration_experiment','record_vibration_experiment'),'Use vibration solve/record commands for elastic vibration')
 ws=app.ws;scene_hash=digest(raw);recording=command=='record_vibration_experiment'
 if command=='author_experiment':
  identifier(args['request_id']);require(args['path'].startswith('experiments/'),'Author under experiments/')
 if recording:
  identifier(args['request_id']);target='elastic_vibration_runs/'+args['request_id']+'.json'
  if ws.path(target).exists():
   prior=read(ws,args['request_id']);require(prior['scene_sha256']==scene_hash,'Request ID already binds a different scene','conflict');return prior
 require(not app.cancelled(),'Elastic vibration cancelled','cancelled')
 with tempfile.TemporaryDirectory(prefix='.elastic-vibration-',dir=ws.root) as tmp,NativeSession(app.binary,tmp) as native:
  path=Path(tmp)/'scene.json';path.write_bytes(raw)
  result=native.call('elastic_vibration_validate' if command in ('author_experiment','validate_experiment') else 'elastic_vibration_run',dict(path=str(path)))
  identity=native.identity
 require(not app.cancelled(),'Elastic vibration cancelled before publication','cancelled')
 if command=='author_experiment':
  receipt=dict(schema='structural_sim_experiment_receipt_v1',request_id=args['request_id'],path=args['path'],scene_sha256=scene_hash)
  # Preflight both immutable names before either publication; matching retries recover partial authoring.
  for path,data in [(args['path'],raw),('experiment_requests/'+args['request_id']+'.json',encode(receipt))]:
   if ws.path(path).exists():require(ws.read(path)==data,'Existing author request or scene differs','conflict')
  ws.directory('experiments');ws.directory('experiment_requests');ws.ensure('experiment_requests/'+args['request_id']+'.json',encode(receipt));ws.ensure(args['path'],raw)
  return dict(**receipt,validation=result)
 result=dict(result,scene_sha256=scene_hash)
 if recording:
  result.update(workbench_sha256=host_identity(),scene=scene,scene_json=raw.decode(),scene_path=args['path'],request_id=args['request_id'],native=identity)
  result=seal(result);ws.directory('elastic_vibration_runs');ws.ensure(target,encode(result))
 return result
