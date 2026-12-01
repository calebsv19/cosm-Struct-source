"""SS8.1–2 actual native admission/order/basis/transport and legacy preservation."""
import argparse,copy,json,math,subprocess,sys,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import Refusal,encode,decode,digest
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--baseline-binary',type=Path);a=p.parse_args();checks=0;rows=[]
def check(ok,msg):
 global checks
 checks+=1;assert ok,msg

def close(x,y):check(math.isclose(x,y,rel_tol=1e-12,abs_tol=1e-12),'Independent basis/order reference')
def refused(fn,status=None):
 try:fn()
 except Refusal as e:check(status is None or e.status==status,'Expected structured refusal '+e.status);return
 raise AssertionError('Expected refusal')
def clean(x):
 if isinstance(x,dict):return {k:clean(v) for k,v in x.items() if k not in ['core_version']}
 if isinstance(x,list):return [clean(v) for v in x]
 return x

def rotate(v,angle):
 # Proper rotation about an oblique (normalized) (1,2,3) axis, independent Rodrigues.
 axis=[x/math.sqrt(14) for x in [1,2,3]];c=math.cos(angle);s=math.sin(angle);dot=sum(x*y for x,y in zip(axis,v));cross=[axis[1]*v[2]-axis[2]*v[1],axis[2]*v[0]-axis[0]*v[2],axis[0]*v[1]-axis[1]*v[0]]
 return [v[i]*c+cross[i]*s+axis[i]*dot*(1-c) for i in range(3)]
contract=decode((ROOT/'config/ss8_foundation.json').read_bytes());check(identity(a.binary)['core_version']==contract['core_version'],'Frozen shared version');check(contract['scope']==['SS8.1','SS8.2'] and not contract['spatial_solve'],'Frozen checkpoint boundary')
with tempfile.TemporaryDirectory(prefix='ss8-foundation-') as td:
 root=Path(td)
 for name in ['spatial_frame_foundation','spatial_shell_foundation','cantilever_nodal']:(root/(name+'.json')).write_bytes((ROOT/'examples'/(name+'.json')).read_bytes())
 frame=decode((root/'spatial_frame_foundation.json').read_bytes());shell=decode((root/'spatial_shell_foundation.json').read_bytes());mixed=copy.deepcopy(shell);mixed['profile']='assembly_3d';mixed['sections']=frame['sections'];mixed['members']=frame['members'];(root/'assembly.json').write_bytes(encode(mixed))
 with NativeSession(a.binary,root) as session:
  session.solve(root/'cantilever_nodal.json');static=session.call('session_state',{});saved=session.call('read_result',dict(expected_revision=session.revision))
  session.call('dynamic_open',dict(path='cantilever_nodal.json',expected_tick=0,period=dict(numerator=1,denominator=10000),steps=8));session.call('dynamic_advance',dict(expected_tick=0,ticks=2));dynamic=session.call('dynamic_read',dict(expected_tick=2,inspection=True))
  for file,profile,count in [('spatial_frame_foundation.json','frame_3d',13),('spatial_shell_foundation.json','shell_3d',24),('assembly.json','assembly_3d',25)]:
   result=session.call('spatial_inspect',dict(path=file));check(result['profile']==profile and result['coordinate_count']==count,'Three typed profiles');check(result==session.call('spatial_validate',dict(path=file)),'Inspect/validate share backend');check(not result['solve_static'] and not result['spatial_operators'] and not result['physical_time_advance'] and not result['ss8_qualified'],'No false solve/admission claim');check('free_coordinates' not in result,'No false numerical free-map claim')
   order=result['order'];check([q['name'] for q in order[:6]]==contract['coordinates']['node_order'],'Spatial global slot ordering');check(all(q['authored_restraint'] for q in order[:6]),'Global support metadata')
   for basis in result['member_bases']+result['panel_bases']:
    axes=basis['axes_local_to_world'];cross=[axes[0][1]*axes[1][2]-axes[0][2]*axes[1][1],axes[0][2]*axes[1][0]-axes[0][0]*axes[1][2],axes[0][0]*axes[1][1]-axes[0][1]*axes[1][0]]
    for i in range(3):
     close(cross[i],axes[2][i])
     for j in range(3):close(sum(axes[i][k]*axes[j][k] for k in range(3)),float(i==j))
   cli=decode(subprocess.check_output([str(a.binary),'--input-root',td,'spatial-inspect',file]));expected=copy.deepcopy(result);expected['revision']=0;check(cli==expected,'Exact actual CLI/agent parity')
   packets=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS8',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list')]
   for index,command in enumerate(['spatial_inspect','spatial_validate'],3):packets.append(dict(jsonrpc='2.0',id=index,method='tools/call',params=dict(name=command,arguments=dict(path=file))))
   proc=subprocess.run([str(a.binary),'--input-root',td,'mcp-stdio'],input=b''.join(encode(x) for x in packets),capture_output=True,check=True);out=[decode(x,4*1024*1024) for x in proc.stdout.splitlines()]
   for index,name in enumerate(['spatial_inspect','spatial_validate'],2):
    check(out[index]['result']['structuredContent']==expected,'Exact actual MCP shared backend');tool=next(x for x in out[1]['result']['tools'] if x['name']==name);check(tool['annotations']['readOnlyHint'] and tool['inputSchema']['required']==['path'],'Discoverable readonly strict schema')
   rows.append(dict(profile=profile,coordinates=count))
  exact=copy.deepcopy(frame);exact['nodes'][0]['xyz_m']=[1000000000000001,0,0];exact['nodes'][1]['xyz_m']=[1000000000000000,0,-0.0];(root/'exact.json').write_bytes(encode(exact));roundtrip=session.call('spatial_inspect',dict(path='exact.json'))
  check(roundtrip['nodes'][1]['xyz_m'][0]==1000000000000001,'Inspection preserves full binary64 position rather than15digit rounding')
  check(math.copysign(1,roundtrip['nodes'][0]['xyz_m'][2])<0,'Inspection preserves signed zero')
  # Global input rotation must rotate every local axis, not change section roll.
  for model in [frame,shell]:
   original=session.call('spatial_inspect',dict(path='spatial_frame_foundation.json' if model['profile']=='frame_3d' else 'spatial_shell_foundation.json'))
   for angle in [.13,.71,1.9]:
    other=copy.deepcopy(model)
    for node in other['nodes']:node['xyz_m']=rotate(node['xyz_m'],angle)
    for member in other['members']:member['local_y_hint']=rotate(member['local_y_hint'],angle)
    (root/'rotated.json').write_bytes(encode(other));result=session.call('spatial_inspect',dict(path='rotated.json'))
    for key in ['member_bases','panel_bases']:
     for old,new in zip(original[key],result[key]):
      for axis,newaxis in zip(old['axes_local_to_world'],new['axes_local_to_world']):
       for x,y in zip(rotate(axis,angle),newaxis):close(x,y)
  # Permutations must not change compiled identity/order (raw input hash differs).
  shuffled=copy.deepcopy(mixed)
  for key in ['nodes','materials','sections','members','panels','supports']:shuffled[key].reverse()
  (root/'shuffled.json').write_bytes(encode(shuffled));one=session.call('spatial_inspect',dict(path='assembly.json'));two=session.call('spatial_inspect',dict(path='shuffled.json'))
  one.pop('input_fingerprint_fnv1a64');two.pop('input_fingerprint_fnv1a64');check(one==two,'Deterministic compiled order independent of input order')
  bad=[]
  def case(model,fn):
   value=copy.deepcopy(model);fn(value);bad.append(value)
  case(frame,lambda x:x.update(schema='structural_sim_model_v1'))
  case(frame,lambda x:x.update(profile='frame_2d'))
  case(frame,lambda x:x.update(coordinate_system='right_handed_y_up_meters'))
  case(frame,lambda x:x.update(length_unit='mm'))
  case(frame,lambda x:x['members'][0].update(local_y_hint=[2,1,3]))
  case(frame,lambda x:x['members'][0].update(local_y_hint=[0,0,0]))
  case(frame,lambda x:x['members'][0].update(release_b=True))
  case(frame,lambda x:x['members'][0].update(release_b=8))
  case(frame,lambda x:x['supports'][0].update(dof_mask=64))
  case(frame,lambda x:x['supports'][0].update(dof_mask=0))
  case(frame,lambda x:x['supports'].append(copy.deepcopy(x['supports'][0])))
  case(frame,lambda x:x['nodes'][0].update(id='x'*48))
  case(frame,lambda x:x['nodes'][0].update(id='bad\\id'))
  case(frame,lambda x:x['nodes'][0].update(xyz_m=[True,1,3]))
  case(frame,lambda x:x['nodes'][0].update(xyz_m=[0,0,0]))
  case(frame,lambda x:x['materials'][0].update(shear_modulus_pa=1))
  case(frame,lambda x:x['materials'][0].update(density_kg_m3=0))
  case(frame,lambda x:x['materials'][0].update(orthotropic={}))
  case(frame,lambda x:x['sections'][0].update(torsion_j_m4=-1))
  case(frame,lambda x:x['members'][0].update(node_b='missing'))
  case(frame,lambda x:x.update(unknown_loads=[]))
  case(frame,lambda x:x.update(nodes=x['nodes']*42))
  case(shell,lambda x:x['nodes'][2].update(xyz_m=[2,.01,1]))
  case(shell,lambda x:x['nodes'][2].update(xyz_m=[2.01,0,1]))
  case(shell,lambda x:x['panels'][0].update(nodes=['a','a','c','d']))
  case(shell,lambda x:x['panels'][0].update(thickness_m=0))
  for key,limit in [('nodes',81),('materials',16),('sections',32),('members',128),('panels',64),('supports',81)]:
   source=shell if key=='panels' else frame;candidate=copy.deepcopy(source);candidate[key]=[copy.deepcopy(source[key][0]) for _ in range(limit+1)];(root/'capacity.json').write_bytes(encode(candidate));refused(lambda:session.call('spatial_inspect',dict(path='capacity.json')), 'capacity')
  for value in bad:
   (root/'bad.json').write_bytes(encode(value));refused(lambda:session.call('spatial_inspect',dict(path='bad.json')))
  for raw in [b'{}',b'{"schema":1,"schema":2}',encode(frame).replace(b'"profile":',b'"profile":"frame_3d","profile":',1),encode(frame).replace(b'"poisson_ratio":0.25',b'"poisson_ratio":NaN'),b' '*1048577]:
   (root/'bad.json').write_bytes(raw);refused(lambda:session.call('spatial_validate',dict(path='bad.json')))
  # Legacy parser refuses a spatial schema; no silent reinterpretation of bit4.
  refused(lambda:session.call('apply_model',dict(path='spatial_frame_foundation.json',expected_revision=session.revision)))
  refused(lambda:session.call('spatial_inspect',dict(path='cantilever_nodal.json')))
  refused(lambda:session.call('spatial_inspect',dict(path='../outside.json')))
  check(session.call('session_state',{})==static and session.call('read_result',dict(expected_revision=session.revision))==saved,'Planar accepted owner preserved through all candidate/refusal paths')
  check(session.call('dynamic_read',dict(expected_tick=2,inspection=True))==dynamic,'Dynamic accepted owner preserved through all spatial inspection')
  check(session.call('capabilities',{})['spatial_solve'] is True,'Capability boundary explicit')
 # Exact before/after qualified planar response, not a test that mirrors new code.
 if a.baseline_binary:
  for name in ['cantilever_nodal','elastic_gravity_frame','uniform_supported_span','membrane_tension','ss6_membrane_three_panel','plate_shelf_patch','plate_orthotropic','ss6_connected_plate_patch']:
   cmd=['--input-root',str(ROOT),'solve-static','examples/'+name+'.json'];old=decode(subprocess.check_output([str(a.baseline_binary),*cmd]),8*1024*1024);new=decode(subprocess.check_output([str(a.binary),*cmd]),8*1024*1024);check(clean(old)==clean(new),'Exact pre/post planar physical result '+name)
  for name in ['cantilever_nodal','membrane_tension','dynamic_plate_model']:
   cmd=['--input-root',str(ROOT),'transient-probe','examples/'+name+'.json'];old=decode(subprocess.check_output([str(a.baseline_binary),*cmd]),8*1024*1024);new=decode(subprocess.check_output([str(a.binary),*cmd]),8*1024*1024);check(clean(old)==clean(new),'Exact pre/post planar trajectory '+name)
report=dict(status='pass',scope='SS8.1–SS8.2 only',checks=checks,profiles=rows,refusal_models=len(bad),baseline_comparisons=11 if a.baseline_binary else 0,native=identity(a.binary),contract_sha256=digest((ROOT/'config/ss8_foundation.json').read_bytes()),test_sha256=digest(Path(__file__).read_bytes()),spatial_solve=False,ss8_qualified=False)
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_bytes(encode(report));print('SS8 foundation',checks,'checks PASS')
