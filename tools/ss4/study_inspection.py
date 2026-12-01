"""Bounded solver-free study view; all receipt/case checks remain SS4-owned."""
from .contracts import encode,MAX_RESULT,require,Refusal
from .results import accepted_request,read_run,read_case
from .inspection import inspection_from_record

def study_inspection(ws,request_id):
 receipt,request=accepted_request(ws,request_id);run=read_run(ws,request_id)
 # Freeze the observed prefix: a worker may publish more cases while we read.
 bundles=[]
 for item in run['completed_cases']:
  record,_,_=read_case(ws,request_id,item['id'],receipt)
  bundles.append(inspection_from_record(ws,request_id,item['id'],run['status'],record))
 return_value=dict(schema='structural_sim_study_inspection_v1',request=request,run=run,bundles=bundles,physical_time_advance=False)
 require(len(encode(return_value))<=MAX_RESULT,'Study inspection exceeds 32 MiB viewer bound','capacity')
 return return_value
