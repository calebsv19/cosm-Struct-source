"""SS8.13–14 real producer, units/bases/admission, frozen mapping and transports.
Variants are explicit qualification inputs; the retained base is actual sCulpt
agent output. No renderer or structural equations are implemented here.
"""
import argparse,copy,json,math,shutil,subprocess,sys,tempfile,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import Refusal,encode,decode,digest
from ss4.dispatch import Workbench
from ss4.storage import Workspace
from ss4.native import identity,NativeSession
from ss8.imports import publish,read
from ss8.convert import convert
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--publisher',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();checks=0;outcomes=[]
def check(ok,why):
 global checks
 checks+=1;assert ok,why

def refused(call,expected=None):
 try:call()
 except Refusal as error:check(expected is None or error.status==expected,'Refusal '+str(error));return error
 raise AssertionError('Expected refusal')
def cli(root,command,args,mode='cli'):
 binary=a.binary.parent/'structural_sim_workbench';base=[str(binary),'--workspace',str(root)]
 if mode=='cli':return decode(subprocess.check_output(base+[command,'--arguments',json.dumps(args)]),32*1024*1024)
 if mode=='agent':
  reply=decode(subprocess.check_output(base+['agent-stdio'],input=encode(dict(id=1,command=command,arguments=args))),32*1024*1024);check(reply['ok'],'agent success');return reply['result']
 packets=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS8',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list'),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name=command,arguments=args))]
 replies=[decode(x,32*1024*1024) for x in subprocess.check_output(base+['mcp-stdio'],input=b''.join(encode(x) for x in packets)).splitlines()];tools=replies[1]['result']['tools'];check(next(x for x in tools if x['name']=='preview_scene')['annotations']['readOnlyHint'],'preview readonly');check(not next(x for x in tools if x['name']=='import_scene')['annotations']['readOnlyHint'],'import write');check(not replies[-1]['result']['isError'],'MCP success');return replies[-1]['result']['structuredContent']
with tempfile.TemporaryDirectory(prefix='ss8-scene-') as td:
 root=Path(td);fixture=ROOT/'tests/fixtures/ss8_scene';shutil.copytree(fixture/'package',root/'package');sel=decode((fixture/'selection.json').read_bytes());sel['package_path']='package';(root/'selection.json').write_bytes(encode(sel));ws=Workspace(root);wb=Workbench(root,a.binary);before={p.name:digest(p.read_bytes()) for p in (root/'package').iterdir()};preview=wb.execute('preview_scene',dict(path='selection.json'));check(preview['numerical_admission'] is False,'descriptor preview scoped');m=preview['model'];mapping=preview['mapping'];check(len(m['nodes'])==11 and len(m['members'])==1 and len(m['panels'])==4,'explicit beam and panel cells');check(mapping['references']==['plane'],'reference excluded');check(len({n['id'] for n in m['nodes']})==11,'no auto weld')
 member=m['members'][0];nodes={n['id']:n['xyz_m'] for n in m['nodes']};check(nodes[member['node_a']]==[0.,0.,0.] and nodes[member['node_b']]==[2.,0.,0.],'beam centerline/midsurface coordinates');sec=m['sections'][0];check(math.isclose(sec['area_m2'],.02,rel_tol=1e-6),'physical section area');check(math.isclose(m['panels'][0]['thickness_m'],.02),'thickness meters')
 imp=wb.execute('import_scene',dict(path='selection.json',request_id='mapped'));check(imp==wb.execute('import_scene',dict(path='selection.json',request_id='mapped')),'exact import replay');check({p.name:digest(p.read_bytes()) for p in (root/'package').iterdir()}==before,'source package bytes unchanged')
 for mode in ('cli','agent','mcp'):check(cli(root,'preview_scene',dict(path='selection.json'),mode)==preview,'real '+mode+' preview parity')
 study=dict(schema='structural_sim_study_v1',request_id='static',failure_policy='stop',cases=[dict(id='case',model_path=imp['model_path'],model_sha256=imp['receipt']['model_sha256'],load_factor=1)])
 (root/'study.json').write_bytes(encode(study));worker=decode(subprocess.check_output([str(a.binary.parent/'structural_sim_worker'),'--workspace',td,'--study','study.json']),32*1024*1024);check(worker['status']=='completed','actual worker solve');raw=wb.execute('read_case',dict(request_id='static',case_id='case'))['result'];beam=raw['members'][0];check(math.isclose(raw['nodes'][next(i for i,x in enumerate(raw['nodes']) if x['id']==member['node_b'])]['displacement'][2],-100*8/(3*1e10*sec['iy_m4']),rel_tol=1e-8),'converted cantilever analytical displacement')
 request=dict(schema='structural_sim_scene_overlay_request_v1',request_id='overlay',import_id='mapped',kind='static',run_id='static',case_id='case',magnification=20);(root/'overlay-request.json').write_bytes(encode(request));overlay=wb.execute('map_scene_result',dict(path='overlay-request.json'));check(overlay['magnification']==20 and overlay['source_geometry_unchanged'],'display-only overlay');check(sum(r['kind']=='panel' for r in overlay['records'])==4,'one source panel maps4 cells');check(all(r['source_object_ids'] for r in overlay['records']),'raw result inverse source identities');check(wb.execute('check_scene_overlay',dict(request_id='overlay',path='selection.json'))['source_matches'],'current exact source accepted')
 for mode in ('cli','agent','mcp'):check(cli(root,'read_scene_overlay',dict(request_id='overlay'),mode)==overlay,'real '+mode+' frozen overlay parity')
 independent=decode(subprocess.check_output([str(a.binary.parent/'structural_sim_reader'),'--workspace',td,'--scene-overlay','overlay']),32*1024*1024);check(independent==overlay,'independent solver-free reader parity')
 # Native package verifier uses the shared verifier, not a Python imitation.
 with NativeSession(a.binary,root) as native:
  v=native.call('scene_verify',dict(path='package',expected_bundle_sha256=sel['expected_bundle_sha256']));check(v==imp['receipt']['source']['verified'],'native shared verification');refused(lambda:native.call('scene_verify',dict(path='package',expected_bundle_sha256='0'*64)))
 # Strict package invalidation includes unselected decoration and extra files.
 (root/'package/extra.txt').write_text('decoration changed');refused(lambda:wb.execute('check_scene_overlay',dict(request_id='overlay',path='selection.json')),'stale_scene');check(wb.execute('read_scene_overlay',dict(request_id='overlay'))==overlay,'frozen overlay remains readable');(root/'package/extra.txt').unlink()
 for mutate in [lambda s:s['objects'][1].update(material_angle_rad=.3),lambda s:s['materials'][0].update(density_kg_m3=601),lambda s:s['supports'][0].update(dof_mask=7)]:
  altered=copy.deepcopy(sel);mutate(altered);(root/'changed.json').write_bytes(encode(altered));refused(lambda:wb.execute('check_scene_overlay',dict(request_id='overlay',path='changed.json')),'stale_scene')
 # Real numerical study and retained dynamic fields map through the same import.
 dynamic=dict(schema='structural_sim_dynamic_run_v1',request_id='transient',model_path=imp['model_path'],model_sha256=imp['receipt']['model_sha256'],config=dict(spatial=True,period=dict(numerator=1,denominator=10000),steps=16),sample_every=4,segment_steps=4);(root/'dynamic.json').write_bytes(encode(dynamic));check(wb.execute('run_dynamic',dict(path='dynamic.json'))['status']=='completed','derived spatial transient');dreq=dict(schema='structural_sim_scene_overlay_request_v1',request_id='dynamic-overlay',import_id='mapped',kind='dynamic',run_id='transient',attempt_id='initial',tick=16,magnification=10);(root/'d-overlay.json').write_bytes(encode(dreq));dview=wb.execute('map_scene_result',dict(path='d-overlay.json'));check(dview['case_time']==dict(case_id=None,tick=16,time_s=.0016),'exact retained case/tick/time mapping');check(any(x['raw'].get('points') for x in dview['records']),'raw XYZ/basis/stress fields mapped')
 from ss8.viewer import bundle as spatial_view
 mapped_dynamic=spatial_view(ws,'',overlay='dynamic-overlay');check(mapped_dynamic['frames'][0]['result']['schema']=='structural_sim_spatial_dynamic_fields_v1' and mapped_dynamic['frames'][0]['tick']==16,'dynamic source overlay keeps instantaneous schema/time')
 # Immutable publication recovery completes the same identity after interruption.
 class Interrupted(Workspace):
  def publish(self,path,data):
   if path=='scene_imports/interrupted/map.json':raise Refusal('injected','publication fault')
   return super().publish(path,data)
 refused(lambda:publish(Interrupted(root),a.binary,'selection.json','interrupted'));refused(lambda:read(ws,'interrupted'));check(publish(ws,a.binary,'selection.json','interrupted')['receipt']['model_sha256']==imp['receipt']['model_sha256'],'same-request publication recovery')
 # Read-after-source-removal requires only the frozen source snapshot and mapping.
 (root/'package').rename(root/'hidden-package');check(wb.execute('read_scene_overlay',dict(request_id='overlay'))==overlay,'offline source removal');(root/'hidden-package').rename(root/'package')
 # Corruption is refused by the frozen reader before any attachment or solve.
 path=root/'scene_imports/mapped/map.json';saved=path.read_bytes();path.write_bytes(saved+b' ');refused(lambda:wb.execute('read_scene_overlay',dict(request_id='overlay')),'corrupt_result');path.write_bytes(saved)
 # Selector and geometry refusals, using the current verified producer package.
 for mutate in [lambda s:s['objects'].append(s['objects'][0]),lambda s:s['objects'][1].update(thickness_m=.03),lambda s:s.update(geometry_convention='guess_local_hierarchy'),lambda s:s['loads'][0].update(object_id='plane'),lambda s:s['objects'][0].update(object_id='missing'),lambda s:s['objects'][1].update(divisions=[9,9])]:
  altered=copy.deepcopy(sel);mutate(altered);(root/'bad.json').write_bytes(encode(altered));refused(lambda:wb.execute('preview_scene',dict(path='bad.json')))
 # Source mutation variants use the shared compiler/package publisher. They are
 # separate qualification inputs, never labeled as fresh producer UI outputs.
 authoring=decode((fixture/'package/scene_authoring.json').read_bytes());variants=[]
 def variant(name,fn,admit=False):
  doc=copy.deepcopy(authoring);fn(doc);path=root/(name+'.json');path.write_bytes(encode(doc));package=root/name;bundle=subprocess.check_output([str(a.publisher),str(path),str(package),doc['scene_id']],text=True).strip();selection=copy.deepcopy(sel);selection['package_path']=name;selection['expected_bundle_sha256']=bundle;return doc,selection
 def object_(doc,id_):return next(o for o in doc['objects'] if o['object_id']==id_)
 def scaled(doc):
  doc['world_scale']=.001
  for o in doc['objects']:
   if 'primitive' in o:
    p=o['primitive'];
    for k in ('width','height','depth'):
     if k in p:p[k]*=1000
    for k in ('x','y','z'):p['frame']['origin'][k]*=1000;o['transform']['position'][k]*=1000
 doc,selection=variant('scaled',scaled);(root/'variant.json').write_bytes(encode(selection));scaledview=wb.execute('preview_scene',dict(path='variant.json'));check(all(math.isclose(x,y,rel_tol=1e-8,abs_tol=1e-12) for before_,after in zip(m['nodes'],scaledview['model']['nodes']) for x,y in zip(before_['xyz_m'],after['xyz_m'])),'world_scale applied exactly once')
 def rotate_baked(doc):
  for o in doc['objects']:
   if o['object_id'] in ('beam','shelf'):
    p=o['primitive'];p['frame']['axis_u']=dict(x=0,y=1,z=0);p['frame']['axis_v']=dict(x=-1,y=0,z=0);o['transform']['rotation']['z']=90
 _,selection=variant('baked_rotated',rotate_baked);(root/'variant.json').write_bytes(encode(selection));rot=wb.execute('preview_scene',dict(path='variant.json'));beam_nodes=[x for x in rot['mapping']['entities'] if x['kind']=='member'][0]['endpoints_m'];check(beam_nodes==[[1.,-1.,0.],[1.,1.,0.]],'baked rotation not reapplied')
 for name,fn in [('scale',lambda d:object_(d,'beam')['transform']['scale'].update(x=2)),('parent',lambda d:object_(d,'obj_line_drawing_layout')['transform']['position'].update(x=1)),('reflected',lambda d:object_(d,'beam')['primitive']['frame']['normal'].update(z=-1)),('unknown_unit',lambda d:d.update(unit_system='feet'))]:
  try:_,selection=variant(name,fn)
  except subprocess.CalledProcessError:
   check(name=='reflected','Only malformed reflected frame may refuse at shared publication');continue
  (root/'variant.json').write_bytes(encode(selection));refused(lambda:wb.execute('preview_scene',dict(path='variant.json')))
 # Long source object IDs and repeated geometry asset references stay distinct.
 longid='beam_'+'x'*50
 def rename(doc):
  object_(doc,'beam')['object_id']=longid
  for relation in doc['hierarchy']:
   if relation['child_object_id']=='beam':relation['child_object_id']=longid
 _,selection=variant('long_id',rename)
 for obj in selection['objects']:
  if obj['object_id']=='beam':obj['object_id']=longid
 for support in selection['supports']:
  if support['target']['object_id']=='beam':support['target']['object_id']=longid
 for load in selection['loads']:
  if load['object_id']=='beam':load['object_id']=longid
 (root/'variant.json').write_bytes(encode(selection));long=wb.execute('preview_scene',dict(path='variant.json'));check(all(len(x['id'])<48 for x in long['model']['nodes']),'collision-checked structural aliases');check(any(longid in x['source_object_ids'] for x in long['mapping']['entities']),'full inverse source ID retained')
 (root/'variant.json').write_bytes(encode(selection));refused(lambda:wb.execute('check_scene_overlay',dict(request_id='overlay',path='variant.json')),'stale_scene')
 # Plane panels have authored thickness; prism thickness cannot be guessed.
 plane=copy.deepcopy(sel);plane['objects']=[dict(object_id='plane',role='panel',material='wood',deflection_limit_m=.01,thickness_m=.02,divisions=[1,1],material_angle_rad=.4)];plane['supports']=[];plane['loads']=[];(root/'plane.json').write_bytes(encode(plane));pv=wb.execute('preview_scene',dict(path='plane.json'));check(pv['model']['panels'][0]['thickness_m']==.02 and pv['mapping']['objects'][0]['axes_local_to_world'][2]==[0.,1.,0.],'plane midsurface/normal/grain mapping')
 # Explicit connection keeps both source identities and carries physical fields.
 connected=copy.deepcopy(sel);connected['connections']=[dict(id='join',a=dict(object_id='beam',node='b'),b=dict(object_id='shelf',node='0:0'),kind=1,dof_mask=63,axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=[0,0,0],offset_b_m=[2,-.5,0],stiffness=[1e4]*6)]
 (root/'connected.json').write_bytes(encode(connected));ci=wb.execute('import_scene',dict(path='connected.json',request_id='connected'));check(next(e for e in ci['mapping']['entities'] if e['kind']=='connection')['source_object_ids']==['beam','shelf'],'explicit two-source connection mapping')
 cs=copy.deepcopy(study);cs['request_id']='connected-run';cs['cases'][0].update(model_path=ci['model_path'],model_sha256=ci['receipt']['model_sha256']);(root/'connected-study.json').write_bytes(encode(cs));check(wb.execute('run_study',dict(path='connected-study.json'))['status']=='completed','connected scene solve')
 cr=copy.deepcopy(request);cr.update(request_id='connected-overlay',import_id='connected',run_id='connected-run');(root/'connected-overlay.json').write_bytes(encode(cr));co=wb.execute('map_scene_result',dict(path='connected-overlay.json'));check(next(e for e in co['records'] if e['kind']=='connection')['source_object_ids']==['beam','shelf'],'connection raw result maps both objects')
 wrong=copy.deepcopy(request);wrong.update(request_id='wrong-model',import_id='connected');(root/'wrong-overlay.json').write_bytes(encode(wrong));refused(lambda:wb.execute('map_scene_result',dict(path='wrong-overlay.json')),'wrong_input')
 changedjoint=copy.deepcopy(connected);changedjoint['connections'][0]['stiffness'][0]*=2;(root/'joint-drift.json').write_bytes(encode(changedjoint));refused(lambda:wb.execute('check_scene_overlay',dict(request_id='connected-overlay',path='joint-drift.json')),'stale_scene')
 # Identical geometry references remain independent instances.
 def instance(doc):
  duplicate=copy.deepcopy(object_(doc,'beam'));duplicate['object_id']='beam_instance';doc['objects'].append(duplicate)
 _,ins=variant('instances',instance);ins['objects'].append(dict(ins['objects'][0],object_id='beam_instance'));(root/'instances.json').write_bytes(encode(ins));iv=wb.execute('preview_scene',dict(path='instances.json'));check(len(iv['model']['members'])==2 and len(iv['model']['nodes'])==13,'repeated asset instances remain separate')
 # Cutouts remain explicit references, never silently filled panels.
 def cutout(doc):object_(doc,'shelf').setdefault('extensions',{}).setdefault('line_drawing',{}).update(opening={})
 _,bad=variant('cutout',cutout);(root/'unsupported.json').write_bytes(encode(bad));refused(lambda:wb.execute('preview_scene',dict(path='unsupported.json')))
 bad['objects'][1]=dict(object_id='shelf',role='reference');bad['supports']=[x for x in bad['supports'] if x['target']['object_id']!='shelf'];bad['loads']=[x for x in bad['loads'] if x['object_id']!='shelf'];(root/'unsupported.json').write_bytes(encode(bad));check(wb.execute('preview_scene',dict(path='unsupported.json'))['mapping']['references']==['plane','shelf'],'unsupported geometry explicit reference')
 # Duplicate JSON identities refuse even when a receipt's semantic fields match.
 artifact=root/'package/scene_export_receipt.json';original=artifact.read_bytes();artifact.write_bytes(b'{\"duplicate\":1,\"duplicate\":2,'+original.lstrip()[1:]);refused(lambda:wb.execute('preview_scene',dict(path='selection.json')));artifact.write_bytes(original)
 # Missing/corrupt artifacts and symlinks refuse before conversion.
 for leaf in ['scene_runtime.json','scene_export_receipt.json']:
  artifact=root/'package'/leaf;original=artifact.read_bytes();artifact.write_bytes(original+b' ' if leaf=='scene_runtime.json' else b'{}');refused(lambda:wb.execute('preview_scene',dict(path='selection.json')));artifact.write_bytes(original)
 link=root/'package/link';link.symlink_to(root/'selection.json');refused(lambda:wb.execute('preview_scene',dict(path='selection.json')));link.unlink()
 missing=root/'package/scene_runtime.json';original=missing.read_bytes();missing.unlink();refused(lambda:wb.execute('preview_scene',dict(path='selection.json')));missing.write_bytes(original)
 # Stored raw copies may outlive both original source and producing result run.
 shutil.rmtree(root/'runs/static');check(wb.execute('read_scene_overlay',dict(request_id='overlay'))==overlay,'frozen overlay independent of original result run')
 outcomes.append(dict(model_sha256=imp['receipt']['model_sha256'],map_sha256=imp['receipt']['map_sha256'],source=imp['receipt']['source'],static_energy_j=raw['strain_energy_j'],mapped_records=len(overlay['records'])))
a.output.write_bytes(encode(dict(status='pass',scope='SS8.13–SS8.14',checks=checks,native=identity(a.binary),outcomes=outcomes,whole_ss8_qualified=False)));print('SS8 scene mapping',checks,'checks PASS')
