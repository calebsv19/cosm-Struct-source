"""Solver-free coherent inspection bundles from frozen study inputs and results."""
from .contracts import decode,encode,digest,require,MAX_RESULT
from .results import accepted_request,read_case,read_run

def inspection_bundle(ws,request_id,case_id):
 receipt,request=accepted_request(ws,request_id)
 run=read_run(ws,request_id)
 record,_,_=read_case(ws,request_id,case_id,receipt)
 return inspection_from_record(ws,request_id,case_id,run['status'],record)

def inspection_from_record(ws,request_id,case_id,run_status,record):
 raw=ws.read(f'runs/{request_id}/inputs/{case_id}.json')
 require(digest(raw)==record['model_sha256'],'Inspection model changed during read','wrong_input')
 bundle=dict(schema='structural_sim_inspection_v1',request_id=request_id,case_id=case_id,profile=decode(raw)['profile'],run_status=run_status,case_status=record['status'],model_sha256=digest(raw),model=decode(raw),case=record,physical_time_advance=False)
 require(len(encode(bundle))<=MAX_RESULT,'Inspection bundle exceeds transport bound','capacity')
 return bundle

def model_bundle(ws,path,binary):
 # Native descriptor admission only; no static solve or study publication.
 import tempfile
 from pathlib import Path
 from .native import NativeSession
 raw=ws.read(path);model=decode(raw)
 with tempfile.TemporaryDirectory(prefix='.inspect-model-',dir=ws.root) as name,NativeSession(binary,name) as session:
  file=Path(name)/'model.json';file.write_bytes(raw);session.call('spatial_validate' if model.get('profile') in ('frame_3d','shell_3d','assembly_3d') else 'validate',dict(path=str(file)))
 return dict(schema='structural_sim_inspection_v1',request_id='model-only',case_id=path,profile=model['profile'],run_status='model_only',case_status='model_only',model_sha256=digest(raw),model=model,case=dict(model_sha256=digest(raw),status='model_only'),physical_time_advance=False)
