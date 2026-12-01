"""Sampled envelope aggregation; recovered-field extrema remain native-owned."""
from .contracts import require,identifier,encode,decode,digest,HASH,MAX_RESULT

def attach(row,result):
 if 'serviceability' in result:row['serviceability']=result['serviceability']
 return row

def envelope(result,rows):
 assessed=[row for row in rows if 'serviceability' in row]
 if assessed:result['peak_serviceability_deflection']=max(assessed,key=lambda r:r['serviceability']['maximum_relative_deflection_m'])
 return result

def seal(result):
 return dict(result,content_sha256=digest(encode(result)))

def read(ws,rid):
 identifier(rid);value=decode(ws.read('experiment_sweeps/'+rid+'.json',MAX_RESULT),MAX_RESULT)
 require(isinstance(value,dict) and value.get('schema') in ('structural_sim_experiment_sweep_v1','structural_sim_surface_sweep_v1') and value.get('request_id')==rid and value.get('physical_time_advance') is False,'Invalid recorded sweep','corrupt_result')
 require(isinstance(value.get('content_sha256'),str) and HASH.fullmatch(value['content_sha256']),'Recorded sweep has no current content seal','unsupported')
 payload={k:v for k,v in value.items() if k!='content_sha256'};require(digest(encode(payload))==value['content_sha256'],'Recorded envelope changed','corrupt_result')
 require(isinstance(value.get('samples'),list) and 1<=len(value['samples'])<=101,'Recorded sample bound','corrupt_result')
 return value
