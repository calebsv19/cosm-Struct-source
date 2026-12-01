"""Immutable source-bound raw-result overlays; frozen reads never integrate."""
import copy
from ss4.contracts import require,closed,identifier,encode,decode,digest,MAX_RESULT
from ss4.results import read_case
from .imports import read as read_import,prepare
from .geometry import number

def result(ws,request,imported):
 r=imported['receipt'];kind=request['kind']
 if kind=='static':
  closed(request,('schema','request_id','import_id','kind','run_id','case_id','magnification'));case,sha,_=read_case(ws,request['run_id'],request['case_id']);require(case['status']=='ok' and case['model_sha256']==r['model_sha256'],'Static result model differs from frozen scene mapping','wrong_input');fields=case['result'];location=dict(case_id=request['case_id'],tick=None,time_s=None);provenance=dict(native=case['native'],host_sha256=case['host_sha256'],result_sha256=sha,run_id=request['run_id'],case_id=request['case_id'])
 elif kind=='dynamic':
  from ss7.reader import receipt
  from ss7.inspection import inspect
  closed(request,('schema','request_id','import_id','kind','run_id','attempt_id','tick','magnification'));accepted,sha=receipt(ws,request['run_id']);require(accepted['model_sha256']==r['model_sha256'] and accepted['config'].get('spatial') is True,'Dynamic result model/profile differs from scene mapping','wrong_input');snapshot=inspect(ws,request['run_id'],request['attempt_id'],request['tick']);fields=snapshot['inspection'];require(fields.get('schema')=='structural_sim_spatial_dynamic_fields_v1','Spatial physical snapshots required');location=dict(case_id=None,tick=request['tick'],time_s=snapshot['state']['time_s']);provenance=dict(native=accepted['native'],host_sha256=accepted['host_sha256'],result_sha256=digest(encode(snapshot)),receipt_sha256=sha,run_id=request['run_id'],attempt_id=request['attempt_id'],tick=request['tick'])
 else:require(False,'Unknown scene result kind','unsupported')
 require(fields.get('schema') in ('structural_sim_spatial_static_v1','structural_sim_spatial_dynamic_fields_v1'),'Only raw spatial physical results can map','unsupported');return fields,location,provenance

def map_result(ws,path):
 raw=ws.read(path);request=decode(raw);require(isinstance(request,dict),'Overlay request must be an object');require(request.get('schema')=='structural_sim_scene_overlay_request_v1','Unknown overlay request schema');rid=identifier(request['request_id']);imported=read_import(ws,request['import_id']);fields,location,provenance=result(ws,request,imported);magnification=number(request['magnification']);require(0<magnification<=1e6,'Display magnification must be positive and bounded');mapping=imported['mapping'];lookup={(e['kind'],e['analysis_id']):e for e in mapping['entities']};records=[]
 for array,kind in [('nodes','node'),('members','member'),('panels','panel'),('connections','connection')]:
  rows=fields.get(array,[]);expected={id_ for k,id_ in lookup if k==kind};require({x['id'] for x in rows}==expected and len(rows)==len(expected),'Result entities do not match frozen mapping','wrong_input')
  for row in rows:
   mapped=lookup[kind,row['id']];records.append(dict(kind=kind,analysis_id=row['id'],source_object_ids=mapped['source_object_ids'],location=copy.deepcopy(mapped),raw=copy.deepcopy(row)))
 overlay=dict(schema='structural_sim_scene_overlay_v1',request_id=rid,import_id=request['import_id'],import_receipt_sha256=digest(encode(imported['receipt'])),source=imported['receipt']['source'],model_sha256=imported['receipt']['model_sha256'],map_sha256=imported['receipt']['map_sha256'],result=provenance,case_time=location,magnification=magnification,coordinate_system=mapping['coordinate_system'],units=mapping['units'],objects=mapping['objects'],records=records,source_geometry_unchanged=True,scope='additive raw physical field mapping; magnification is display-only, no smoothing or accepted geometry rewrite',physical_time_advance=False)
 data=encode(overlay);require(len(data)<=MAX_RESULT,'Overlay exceeds bound','capacity');base='scene_overlays/'+rid;ws.directory(base);receipt=dict(schema='structural_sim_scene_overlay_receipt_v1',request_id=rid,request_sha256=digest(raw),overlay_sha256=digest(data));ws.ensure(base+'/receipt.json',encode(receipt));ws.ensure(base+'/request.json',raw);ws.ensure(base+'/overlay.json',data);ws.ensure(base+'/READY',(digest(encode(receipt))+'\n').encode());return read_overlay(ws,rid)

def read_overlay(ws,rid):
 identifier(rid);base='scene_overlays/'+rid;receipt_raw=ws.read(base+'/receipt.json');r=decode(receipt_raw);require(r.get('schema')=='structural_sim_scene_overlay_receipt_v1' and r.get('request_id')==rid and ws.read(base+'/READY')==(digest(receipt_raw)+'\n').encode(),'Overlay receipt/seal differs','corrupt_result');data=ws.read(base+'/overlay.json',MAX_RESULT);require(digest(data)==r['overlay_sha256'] and digest(ws.read(base+'/request.json'))==r['request_sha256'],'Overlay/request bytes differ','corrupt_result');overlay=decode(data,MAX_RESULT);imported=read_import(ws,overlay['import_id']);require(overlay['map_sha256']==imported['receipt']['map_sha256'] and overlay['source']==imported['receipt']['source'] and overlay['import_receipt_sha256']==digest(encode(imported['receipt'])),'Frozen overlay source binding differs','wrong_input');return overlay

def check_current(ws,binary,rid,path):
 overlay=read_overlay(ws,rid);current=prepare(ws,binary,path);require(current['source']==overlay['source'] and digest(current['mapping_raw'])==overlay['map_sha256'] and digest(current['model_raw'])==overlay['model_sha256'],'Current scene/assignment differs from frozen overlay; attachment refused','stale_scene');return dict(schema='structural_sim_scene_overlay_attachment_v1',request_id=rid,source_matches=True,map_sha256=overlay['map_sha256'],model_sha256=overlay['model_sha256'],scope='read-only exact current-source compatibility; no source write or live UI attachment',physical_time_advance=False)
