"""Transactional thermal/plastic runs and solver-free sealed readback."""
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path
from ss4.contracts import require,closed,identifier,encode,decode,digest,MAX_RESULT
from ss4.engine import host_identity
from .plastic_contract import prepare,prepare_raw,recheck,specification,derive
from .thermal_source import THERMAL_LIMIT

TOTAL=32*1024*1024
NAMES={'request.json','template.json','thermal-source.json','document.json','map.json','samples.json','frozen.json'}

def owner(binary):
 p=Path(binary).resolve().parent/'structural_sim_beam_history';meta=decode((p.parent.parent/'beam_identity.json').read_bytes())
 require(digest(p.read_bytes())==meta['binary_sha256'],'Beam owner binary differs from build identity','identity_mismatch')
 require(all(Path(k).is_file() and digest(Path(k).read_bytes())==h for k,h in meta['inputs'].items()),'Beam owner source changed since build','identity_mismatch')
 return p,meta

def preview(ws,thermal,path):
 with tempfile.TemporaryDirectory(prefix='.plastic-preview-',dir=ws.root) as tmp:
  spec,source,doc,mapping,samples,_=prepare(ws,thermal,path,tmp)
 return dict(schema='structural_sim_thermal_plastic_preview_v1',request_id=spec['request_id'],source=source,mapping=mapping,samples=samples,document=doc,numerical_admission=False,physical_time_advance=False)

def run(ws,binary,thermal,path,cancelled=lambda:False):
 with tempfile.TemporaryDirectory(prefix='.plastic-run-',dir=ws.root) as tmp:
  root=Path(tmp);spec,source,doc,mapping,samples,files=prepare(ws,thermal,path,root);rid=spec['request_id'];executable,meta=owner(binary);host=host_identity()
  source=dict(source,beam_binary_sha256=meta['binary_sha256'],host_sha256=host)
  input_path=root/'document.json';input_path.write_bytes(files['document.json']);output=root/'frames.json'
  require(not cancelled(),'Cancelled before beam execution','cancelled')
  with (root/'stderr.log').open('wb') as errors:
   p=subprocess.Popen([str(executable),str(input_path),str(output)],stdout=subprocess.DEVNULL,stderr=errors);deadline=time.monotonic()+60
   try:
    while p.poll() is None:
     if cancelled() or time.monotonic()>deadline:
      p.send_signal(signal.SIGTERM)
      try:p.wait(timeout=5)
      except subprocess.TimeoutExpired:p.kill();p.wait(timeout=5)
      require(False,'Cancelled or timed out during beam history','cancelled' if cancelled() else 'worker_failure')
     try:p.wait(timeout=.02)
     except subprocess.TimeoutExpired:pass
   finally:
    if p.poll() is None:p.kill();p.wait(timeout=5)
  require(p.returncode==0,'Beam history refused: '+(root/'stderr.log').read_text()[:300],'numerical_failure')
  frames=decode(output.read_bytes(),TOTAL);require(len(frames)==len(samples),'Incomplete accepted history','worker_failure')
  document=files['document.json'].decode();payload=dict(schema='structural_sim_accepted_thermal_plastic_beam_v1',document_json=document,document_sha256=digest(files['document.json']),provenance=source,samples=samples,frames=frames,physical_time_advance=False)
  payload_raw=encode(payload);files['frozen.json']=encode(dict(schema='structural_sim_frozen_beam_history_v1',payload_json=payload_raw.decode(),payload_sha256=digest(payload_raw)))
  require(len(files['frozen.json'])<=16*1024*1024 and sum(map(len,files.values()))<=TOTAL,'Frozen history storage bound','capacity')
  require(not cancelled(),'Cancelled before history publication','cancelled');recheck(ws,path,spec,files);require(owner(binary)[1]==meta and host_identity()==host,'Owner/source changed during integration','identity_mismatch')
  receipt=dict(schema='structural_sim_thermal_plastic_receipt_v1',request_id=rid,source=source,files={k:digest(v) for k,v in sorted(files.items())},physical_time_advance=False,restart='deterministic full-prefix replay from virgin owner; no material checkpoint migration')
  # Preflight all existing bytes before completing interrupted publication.
  base='thermal_plastic_runs/'+rid
  for name,raw in dict(files,**{'receipt.json':encode(receipt),'READY':(digest(encode(receipt))+'\n').encode()}).items():
   if ws.path(base+'/'+name).exists():require(ws.read(base+'/'+name,MAX_RESULT)==raw,'Same run identity already contains different bytes','conflict')
  ws.directory(base);ws.ensure(base+'/receipt.json',encode(receipt))
  for name,raw in files.items():ws.ensure(base+'/'+name,raw)
  ws.ensure(base+'/READY',(digest(encode(receipt))+'\n').encode())
 return read(ws,rid)

def read(ws,rid):
 identifier(rid);base='thermal_plastic_runs/'+rid;raw=ws.read(base+'/receipt.json');receipt=decode(raw)
 closed(receipt,('schema','request_id','source','files','physical_time_advance','restart'))
 require(receipt['schema']=='structural_sim_thermal_plastic_receipt_v1' and receipt['request_id']==rid and receipt['physical_time_advance'] is False and set(receipt['files'])==NAMES and ws.read(base+'/READY')==(digest(raw)+'\n').encode(),'Unsealed plastic history','corrupt_result')
 files={k:ws.read(base+'/'+k,MAX_RESULT) for k in NAMES};require(sum(map(len,files.values()))<=TOTAL and all(digest(files[k])==h for k,h in receipt['files'].items()),'Saved artifact bytes changed','corrupt_result')
 spec=specification(decode(files['request.json']));trace=decode(files['thermal-source.json'],THERMAL_LIMIT)['payload']['trace'];source=receipt['source']
 require(spec['request_id']==rid and spec['model_sha256']==digest(files['template.json'])==source['template_sha256'] and spec['result_sha256']==digest(files['thermal-source.json'])==source['thermal_sha256'] and digest(files['request.json'])==source['request_sha256'] and spec['engine']==trace['engine']==source['engine'] and spec['scenario_digest_fnv1a64']==trace['scenario_digest_fnv1a64']==source['scenario_digest_fnv1a64'],'Saved source provenance differs','corrupt_result')
 doc,mapping,samples=derive(decode(files['template.json']),trace,spec)
 require(encode(doc)==files['document.json'] and encode(mapping)==files['map.json'] and encode(samples)==files['samples.json'],'Saved mapping/time differs','corrupt_result')
 envelope=decode(files['frozen.json'],TOTAL);closed(envelope,('schema','payload_json','payload_sha256'));require(envelope['schema']=='structural_sim_frozen_beam_history_v1' and isinstance(envelope['payload_json'],str),'Invalid frozen envelope','corrupt_result');payload_raw=envelope['payload_json'].encode();require(digest(payload_raw)==envelope['payload_sha256'],'Frozen payload changed','corrupt_result');payload=decode(payload_raw,TOTAL)
 closed(payload,('schema','document_json','document_sha256','provenance','samples','frames','physical_time_advance'))
 require(payload['schema']=='structural_sim_accepted_thermal_plastic_beam_v1' and payload['document_json'].encode()==files['document.json'] and payload['document_sha256']==digest(files['document.json']) and payload['provenance']==source and payload['samples']==samples and payload['physical_time_advance'] is False and len(payload['frames'])==len(samples),'Frozen accepted history binding differs','corrupt_result')
 for i,frame in enumerate(payload['frames']):
  require(frame['frame']==i and frame['accepted_step']==i+1 and frame['count']==len(samples) and frame['source_sha256']==payload['document_sha256'],'Frozen frame identity differs','corrupt_result')
 return dict(schema='structural_sim_thermal_plastic_readback_v1',receipt=receipt,provenance=source,samples=samples,mapping=mapping,frames=payload['frames'],frozen_path=base+'/frozen.json',physical_time_advance=False)

def author(ws,thermal,path,mapping):
 raw=encode(mapping)
 with tempfile.TemporaryDirectory(prefix='.plastic-author-',dir=ws.root) as tmp:
  spec,source,_,_,_,_=prepare_raw(ws,thermal,raw,tmp)
 ws.publish(path,raw)
 return dict(schema='structural_sim_thermal_plastic_author_v1',request_id=spec['request_id'],path=path,sha256=digest(raw),source=source,numerical_admission=False)
