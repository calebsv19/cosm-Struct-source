"""Read-only preview and immutable import publication using existing Workspace.
No solver equations, authoring writes, package promotion or implicit load inference.
"""
import tempfile,stat
from pathlib import Path
from ss4.contracts import require,closed,identifier,encode,decode,digest,Refusal,MAX_RESULT
from ss4.native import NativeSession,identity
from ss4.engine import host_identity
from .convert import convert,VERSION
LIMIT_BYTES=16*1024*1024

def snapshot(ws,relative):
 root=ws.path(relative);require(root.is_dir(),'Package path must be a directory');files={};total=0
 for p in sorted(root.rglob('*')):
  rel=str(p.relative_to(ws.root));safe=ws.path(rel);require(not safe.is_symlink(),'Package symlink refused')
  if safe.is_dir():continue
  require(stat.S_ISREG(safe.stat().st_mode),'Package entry must be regular');raw=ws.read(rel,LIMIT_BYTES);total+=len(raw);require(total<=LIMIT_BYTES and len(files)<256,'Package snapshot bound exceeded','capacity');files[str(p.relative_to(root))]=raw
 require(all(x in files for x in ('scene_package.json','scene_authoring.json','scene_runtime.json','scene_dependencies.json','scene_export_receipt.json')),'Compiled sCulpt package artifacts required');return files

def file_identity(files):return {k:digest(v) for k,v in sorted(files.items())}
def selection_value(raw):
 value=decode(raw);require(isinstance(value,dict),'Selection must be an object');return value

def prepare(ws,binary,path):
 raw=ws.read(path);selection=selection_value(raw);package=selection.get('package_path');expected=selection.get('expected_bundle_sha256');require(isinstance(expected,str) and len(expected)==64 and all(x in '0123456789abcdef' for x in expected),'Externally expected bundle digest required');files=snapshot(ws,package)
 # Reject ambiguous JSON in every contract artifact, including the receipt.
 for leaf in ('scene_package.json','scene_authoring.json','scene_runtime.json','scene_dependencies.json','scene_export_receipt.json'):decode(files[leaf],LIMIT_BYTES)
 # Verify the exact snapshot, not a subsequently changed source path.
 with tempfile.TemporaryDirectory(prefix='.scene-preview-',dir=ws.root) as td:
  root=Path(td);(root/'package').mkdir()
  for name,data in files.items():p=root/'package'/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(data)
  with NativeSession(binary,root) as native:
   verified=native.call('scene_verify',dict(path='package',expected_bundle_sha256=expected));runtime=decode(files['scene_runtime.json'],LIMIT_BYTES);authoring=decode(files['scene_authoring.json'],LIMIT_BYTES);manifest=decode(files['scene_package.json']);require(manifest.get('schema')=='sculpt_scene_package_v1' or manifest.get('schema_variant')=='sculpt_scene_package_v1','Expected sCulpt package descriptor');require(manifest.get('schema_family')=='sculpt_scene_package' and manifest.get('schema_version')==1 and manifest.get('scene_id')==runtime.get('scene_id'),'Package schema/scene identity mismatch');
   for name,leaf in [('authoring','scene_authoring.json'),('runtime','scene_runtime.json'),('dependencies','scene_dependencies.json'),('export_receipt','scene_export_receipt.json')]:
    require(manifest.get(name,{}).get('path')==leaf,'Unsafe/unsupported package artifact path');
   require(manifest['runtime'].get('state')=='compiled' and manifest['dependencies'].get('state')=='compiled' and manifest['export_receipt'].get('state')=='verified','Package must declare compiled/verified derived artifacts');require(authoring.get('scene_id')==runtime.get('scene_id'),'Source/runtime scene ID mismatch');source=dict(bundle_sha256=expected,files=file_identity(files),selection_sha256=digest(raw),scene_id=runtime['scene_id'],verified=verified)
   try:model,mapping=convert(runtime,selection,source)
   except Refusal:raise
   except (ValueError,TypeError,KeyError,AttributeError,ArithmeticError) as error:raise Refusal('invalid_model','Malformed or unsupported structural selection/geometry') from error
   model_raw=encode(model);require(len(model_raw)<=1024*1024,'Derived model exceeds input bound','capacity');(root/'model.json').write_bytes(model_raw);admitted=native.call('spatial_validate',dict(path='model.json'))
 require(file_identity(snapshot(ws,package))==source['files'] and ws.read(path)==raw,'Source changed during scene preview','input_changed');mapping_raw=encode(mapping);require(len(mapping_raw)<=MAX_RESULT,'Mapping exceeds bound','capacity');return dict(selection=selection,raw=raw,files=files,model=model,model_raw=model_raw,mapping=mapping,mapping_raw=mapping_raw,source=source,validation=admitted,native=identity(binary),host_sha256=host_identity())

def preview(ws,binary,path):
 p=prepare(ws,binary,path);return dict(schema='structural_sim_scene_preview_v1',model=p['model'],mapping=p['mapping'],model_sha256=digest(p['model_raw']),map_sha256=digest(p['mapping_raw']),validation=p['validation'],physical_time_advance=False,numerical_admission=False,scope='source-verified explicit geometry/descriptor conversion; solve admission is separate')

def publish(ws,binary,path,rid):
 identifier(rid);p=prepare(ws,binary,path);base='scene_imports/'+rid;receipt=dict(schema='structural_sim_scene_import_v1',request_id=rid,adapter=VERSION,source=p['source'],model_sha256=digest(p['model_raw']),map_sha256=digest(p['mapping_raw']),native=p['native'],host_sha256=p['host_sha256']);ws.directory(base)
 # First bind identity, then ensure every immutable artifact. Same exact request
 # safely finishes interrupted initialization; other bytes cannot adopt the ID.
 ws.ensure(base+'/receipt.json',encode(receipt));ws.ensure(base+'/selection.json',p['raw']);ws.ensure(base+'/model.json',p['model_raw']);ws.ensure(base+'/map.json',p['mapping_raw']);ws.directory(base+'/source')
 for name,raw in p['files'].items():
  parent=Path(name).parent
  if str(parent)!='.':ws.directory(base+'/source/'+str(parent))
  ws.ensure(base+'/source/'+name,raw)
 ws.ensure(base+'/READY',(digest(encode(receipt))+'\n').encode());return read(ws,rid)

def read(ws,rid):
 identifier(rid);base='scene_imports/'+rid;raw=ws.read(base+'/receipt.json',MAX_RESULT);r=decode(raw,MAX_RESULT);require(r.get('schema')=='structural_sim_scene_import_v1' and r.get('request_id')==rid and ws.read(base+'/READY')==(digest(raw)+'\n').encode(),'Import is not sealed or has changed','corrupt_result');model=ws.read(base+'/model.json');mapping=ws.read(base+'/map.json',MAX_RESULT);selection=ws.read(base+'/selection.json');require(digest(model)==r['model_sha256'] and digest(mapping)==r['map_sha256'] and digest(selection)==r['source']['selection_sha256'],'Import model/map/selection changed','corrupt_result');require(file_identity(snapshot(ws,base+'/source'))==r['source']['files'],'Frozen scene package changed','corrupt_result');m=decode(mapping,MAX_RESULT);require(m['model_sha256']==r['model_sha256'] and m['source']==r['source'],'Source/model mapping binding differs','corrupt_result');return dict(schema='structural_sim_scene_import_readback_v1',receipt=r,model_path=base+'/model.json',model=decode(model),mapping=m,physical_time_advance=False)
