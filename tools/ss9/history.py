"""Bounded exact-sample static studies using the existing thermal-strain native call.
All candidates stage before immutable publication; no physical time advancement.
"""
import tempfile
from pathlib import Path
from ss4.contracts import require, closed, identifier, encode, decode, digest, MAX_RESULT
from ss4.native import NativeSession, identity
from ss4.engine import host_identity
from .mapping import specification, derive
from .thermal_source import validate, THERMAL_LIMIT

TOTAL_LIMIT=128*1024*1024

def prepare(ws, binary, thermal_binary, path, root):
 raw=ws.read(path); spec=specification(decode(raw))
 model_raw=ws.read(spec['model_path']); result_raw=ws.read(spec['result_path'],THERMAL_LIMIT)
 require(digest(model_raw)==spec['model_sha256'] and digest(result_raw)==spec['result_sha256'],
         'Thermal result or structural template differs from pinned bytes', 'input_changed')
 trace,validator=validate(result_raw,thermal_binary,root,spec)
 with NativeSession(binary,root) as native:
  template=Path(root)/'template.json'; template.write_bytes(model_raw)
  native.call('spatial_validate',dict(path=str(template)))
  model,mapping,samples=derive(decode(model_raw),trace,spec)
  model_bytes=encode(model); require(len(model_bytes)<=1024*1024,'Derived model byte bound','capacity')
  (Path(root)/'model.json').write_bytes(model_bytes)
  native.call('spatial_validate',dict(path='model.json'))
 source=dict(result_sha256=digest(result_raw),template_sha256=digest(model_raw),
             mapping_sha256=digest(raw),engine=trace['engine'],
             scenario_digest_fnv1a64=trace['scenario_digest_fnv1a64'],
             assembly_id=spec['assembly_id'],axis=spec['axis'],validator=validator)
 require(ws.read(path)==raw and ws.read(spec['model_path'])==model_raw and
         ws.read(spec['result_path'],THERMAL_LIMIT)==result_raw,'Inputs changed during preparation','input_changed')
 files={'request.json':raw,'template.json':model_raw,'thermal-source.json':result_raw,
        'model.json':model_bytes,'map.json':encode(mapping)}
 return spec,source,samples,files

def preview(ws,binary,thermal_binary,path):
 from .assembly_contract import SCHEMA as ASSEMBLY_SCHEMA
 document=decode(ws.read(path));require(isinstance(document,dict),'Thermal mapping must be an object')
 if document.get('schema')==ASSEMBLY_SCHEMA:
  from .assembly_preview import preview as assembly_preview
  return assembly_preview(ws,binary,thermal_binary,path)
 with tempfile.TemporaryDirectory(prefix='.thermal-preview-',dir=ws.root) as root:
  spec,source,samples,files=prepare(ws,binary,thermal_binary,path,root)
 return dict(schema='structural_sim_thermal_preview_v1',request_id=spec['request_id'],source=source,
             model=decode(files['model.json']),mapping=decode(files['map.json']),samples=samples,
             physical_time_advance=False,numerical_admission=False,
             scope='native-validated TS9 observations and structural descriptors; numerical solve is separate')

def run(ws,binary,thermal_binary,path,cancelled=lambda:False):
 from .assembly_contract import SCHEMA as ASSEMBLY_SCHEMA
 document=decode(ws.read(path));require(isinstance(document,dict),'Thermal mapping must be an object')
 if document.get('schema')==ASSEMBLY_SCHEMA:
  from .assembly_engine import run as assembly_run
  return assembly_run(ws,binary,thermal_binary,path,cancelled)
 with tempfile.TemporaryDirectory(prefix='.thermal-run-',dir=ws.root) as root:
  spec,source,samples,files=prepare(ws,binary,thermal_binary,path,root)
  native_identity=identity(binary); host=host_identity(); total=sum(map(len,files.values())); cases=[]; staged=[]
  with NativeSession(binary,root) as native:
   for sample in samples:
    require(not cancelled(),'Thermal history cancelled before next static sample','cancelled')
    thermal=encode(sample['thermal']); (Path(root)/'temperature.json').write_bytes(thermal)
    result=native.call('spatial_solve',dict(path='model.json',thermal_path='temperature.json',load_factor=spec['load_factor']))
    time={k:sample[k] for k in ('sample','time_num','time_den')}
    record=dict(schema='structural_sim_thermal_snapshot_v1',**time,result=result,
                model_sha256=digest(files['model.json']),thermal_sha256=digest(thermal),source=source,
                mechanical_load_factor=spec['load_factor'],physical_time_advance=False)
    staged.append(record)
    stem='sample-'+str(sample['sample']); files[stem+'-thermal.json']=thermal; files[stem+'.json']=encode(record)
    total+=len(thermal)+len(files[stem+'.json']); require(total<=TOTAL_LIMIT,'Thermal study output budget','capacity')
    cases.append(dict(**time,thermal_path=stem+'-thermal.json',result_path=stem+'.json'))
  require(not cancelled(),'Thermal study cancelled before publication','cancelled')
  require(identity(binary)==native_identity and host_identity()==host,'Structural source changed during study','identity_mismatch')
  # Recheck originals after all solves; a failed/cancelled candidate publishes nothing.
  require(ws.read(path)==files['request.json'] and ws.read(spec['model_path'])==files['template.json'] and
          ws.read(spec['result_path'],THERMAL_LIMIT)==files['thermal-source.json'],'Source changed during study','input_changed')
  receipt=dict(schema='structural_sim_thermal_history_v1',request_id=spec['request_id'],status='completed',
               source=source,native=native_identity,host_sha256=host,samples=cases,
               files={k:digest(v) for k,v in sorted(files.items())},physical_time_advance=False,
               scope='independent quasi-static equilibria at exact stored TS9 sample times; no interpolation or thermal dynamics')
  base='thermal_runs/'+spec['request_id']
  response=dict(schema='structural_sim_thermal_history_readback_v1',status='completed',receipt=receipt,model_path=base+'/model.json',mapping=decode(files['map.json']),snapshots=staged,physical_time_advance=False)
  require(len(encode(response))<=MAX_RESULT,'Aggregated readback response exceeds byte bound','capacity')
  ws.directory(base)
  # Identity binds first. Exact retries can finish interrupted publication; differing candidates conflict.
  ws.ensure(base+'/receipt.json',encode(receipt))
  for name,raw in files.items():ws.ensure(base+'/'+name,raw)
  ws.ensure(base+'/READY',(digest(encode(receipt))+'\n').encode())
 return read(ws,spec['request_id'])

def read(ws,rid):
 identifier(rid); base='thermal_runs/'+rid; raw=ws.read(base+'/receipt.json'); receipt=decode(raw)
 if isinstance(receipt,dict) and receipt.get('schema')=='structural_sim_thermal_assembly_history_v1':
  from .assembly_reader import read as assembly_read
  return assembly_read(ws,rid)
 closed(receipt,('schema','request_id','status','source','native','host_sha256','samples','files','physical_time_advance','scope'))
 require(receipt['schema']=='structural_sim_thermal_history_v1' and receipt['request_id']==rid and
         receipt['status']=='completed' and receipt['physical_time_advance'] is False and
         ws.read(base+'/READY')==(digest(raw)+'\n').encode(),'Unsealed thermal study','corrupt_result')
 require(isinstance(receipt['samples'],list) and 1<=len(receipt['samples'])<=64,'Saved sample count bound','corrupt_result')
 expected={'request.json','template.json','thermal-source.json','model.json','map.json'}
 for s in receipt['samples']:
  closed(s,('sample','time_num','time_den','thermal_path','result_path'))
  require(type(s['sample']) is int and 0<=s['sample']<=1000 and
          s['thermal_path']=='sample-'+str(s['sample'])+'-thermal.json' and
          s['result_path']=='sample-'+str(s['sample'])+'.json','Invalid saved sample paths','corrupt_result')
  expected.update((s['thermal_path'],s['result_path']))
 require(set(receipt['files'])==expected,'Unexpected or missing saved files','corrupt_result')
 files={};total=0
 for name,h in receipt['files'].items():
  data=ws.read(base+'/'+name,MAX_RESULT);total+=len(data)
  require(total<=TOTAL_LIMIT and digest(data)==h,'Frozen thermal artifact changed','corrupt_result');files[name]=data
 spec=specification(decode(files['request.json'])); trace=decode(files['thermal-source.json'],THERMAL_LIMIT)['payload']['trace']
 source=receipt['source']
 require(spec['request_id']==rid and digest(files['request.json'])==source['mapping_sha256'] and
         digest(files['template.json'])==source['template_sha256']==spec['model_sha256'] and
         digest(files['thermal-source.json'])==source['result_sha256']==spec['result_sha256'] and
         source['engine']==spec['engine']==trace['engine'] and
         source['scenario_digest_fnv1a64']==spec['scenario_digest_fnv1a64']==trace['scenario_digest_fnv1a64'],
         'Saved source binding differs','corrupt_result')
 model,mapping,samples=derive(decode(files['template.json']),trace,spec)
 require(encode(model)==files['model.json'] and encode(mapping)==files['map.json'] and
         len(samples)==len(receipt['samples']),'Saved mapping differs','corrupt_result')
 results=[]
 for s,entry in zip(samples,receipt['samples']):
  require(all(entry[k]==s[k] for k in ('sample','time_num','time_den')),'Saved exact time differs','corrupt_result')
  thermal=files[entry['thermal_path']]; record=decode(files[entry['result_path']],MAX_RESULT)
  require(encode(s['thermal'])==thermal and record['source']==source and record['model_sha256']==digest(files['model.json']) and
          record['thermal_sha256']==digest(thermal) and record['mechanical_load_factor']==spec['load_factor'] and
          all(record[k]==s[k] for k in ('sample','time_num','time_den')),'Saved thermal snapshot binding differs','corrupt_result')
  results.append(record)
 response=dict(schema='structural_sim_thermal_history_readback_v1',status='completed',receipt=receipt,
               model_path=base+'/model.json',mapping=mapping,snapshots=results,physical_time_advance=False)
 require(len(encode(response))<=MAX_RESULT,'Saved readback response exceeds bound','capacity')
 return response
