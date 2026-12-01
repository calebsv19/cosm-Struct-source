"""CP3.8 independently authored audit cases: typed replay, physical scope, source receipts."""
import argparse,json,sys,copy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ss4.contracts import encode,decode,Refusal
from ss4.storage import Workspace
from ss4.native import NativeSession
from ss9 import session
from ss9.fields import enrich,QUANTITIES
from ss8.viewer import frame
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--scratch',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.scratch.mkdir();base=a.scratch/'replay';(base/'inspection_sessions/audit/responses').mkdir(parents=True);ws=Workspace(base);checks=0

def check(x):
 global checks
 assert x;checks+=1

def refused(fn,status):
 try:fn()
 except Refusal as e:check(e.status==status);return
 raise AssertionError('Expected refusal')
request=dict(session_id='audit',request_id='request',expected_revision=0,content_sha256='a'*64,command=dict(operation='axes',value=True))
path=base/'inspection_sessions/audit/responses/request.json'
reply=dict(request=request,request_bytes=encode(request).decode(),status='applied',revision=0,display=dict(content_sha256='a'*64))
path.write_bytes(encode(reply));check(session.command(ws,**request)==reply)
for value in [1,1.0,'true',False]:refused(lambda:session.command(ws,**dict(request,command=dict(operation='axes',value=value))),'conflict')
# Native JSON serialization may normalize1.0 to1. Exact raw identity must still
# accept the original floating-point request and reject a changed lexical number.
request['command']=dict(operation='magnification',value=1.0);reply=dict(reply,request=dict(request,command=dict(operation='magnification',value=1)),request_bytes=encode(request).decode());path.write_bytes(encode(reply));check(session.command(ws,**request)==reply);refused(lambda:session.command(ws,**dict(request,command=dict(operation='magnification',value=1))),'conflict')
old=dict(reply);old.pop('request_bytes');path.write_bytes(encode(old));refused(lambda:session.command(ws,**request),'unverifiable_reply')
root=Path(__file__).resolve().parents[1];model=json.loads((root/'examples/thermal_slender_member.json').read_bytes());thermal=json.loads((root/'examples/thermal_slender_temperature.json').read_bytes())
model['supports'].append(dict(id='roller',node='b',dof_mask=2));model_file=a.scratch/'model.json';thermal_file=a.scratch/'thermal.json';model_file.write_bytes(encode(model));thermal_file.write_bytes(encode(thermal))
def view(result):
 f=frame(model,result,'audit');t=thermal['members'][0];m=model['members'][0];f['cells']=[dict(cell_id='audit:0',layer_id='audit',member=m['id'],node_a=m['node_a'],node_b=m['node_b'],material=m['material'],section=m['section'],begin_m=0,end_m=1,**{k:t[k] for k in ['temperature_k','stress_free_temperature_k','expansion_per_k']})];return enrich(f)
with NativeSession(a.binary.resolve(),a.scratch) as native:
 result=native.call('spatial_solve',dict(path='model.json',thermal_path='thermal.json',load_factor=1));f=view(result);node=next(n for n in result['nodes'] if n['id']=='b');marker=next(p for p in f['points'] if p['kind']=='supports' and p['id']=='roller');check(node['displacement'][0]>0);check(marker['u']==node['displacement'][:3]);check(abs(marker['fields']['displacement_m']-node['displacement'][0])<1e-12)
 # Supported end translations vanish under gravity, yet the accepted member
 # polynomial sags in its interior. Preserve/report nodal scope, not an extrema claim.
 model['gravity_m_s2']=[0,-9.81,0];model_file.write_bytes(encode(model));thermal['members'][0]['temperature_k']=thermal['members'][0]['stress_free_temperature_k'];thermal_file.write_bytes(encode(thermal));result=native.call('spatial_solve',dict(path='model.json',thermal_path='thermal.json',load_factor=1));f=view(result);interior=max(p['fields']['displacement_m'] for p in f['points'] if p['kind']=='members');check(interior>1e-8);check(f['summary']['max_translation_m']<interior);check('nodes only' in f['summary']['translation_scope'])
check(next(q for q in QUANTITIES if q[0]=='axial_force_n')[1].startswith('Mean'))
a.output.write_bytes(encode(dict(status='passed',checks=checks,partial_support_displacement_m=node['displacement'][0],interior_sampled_translation_m=interior,nodal_translation_m=f['summary']['max_translation_m'],scope='direct accepted native fields plus exact request/reply identity; no numerical law changes')));print('CP3.8 independent semantic audit PASS',checks)
