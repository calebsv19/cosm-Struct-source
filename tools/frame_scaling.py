#!/usr/bin/env python3
"""Explicit larger-profile study; retained records are immutable and solver-free."""
import argparse,copy,json,time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from distributed_braces import frame
from slack_braces import weighted,request,binding
from brace_gravity.author import identity as gravity_identity
from nonlinear_braced_assembly import execute
from loaded_braced_assembly import excitation
from frame_record_chunks import read_case as read_record,publish_case
from braced_frame_assembly import encoded
from ss4.contracts import digest,require
from ss4.storage import Workspace
CONTRACT=dict(brace_meshes=[12,16,24,32,48,64],beam_column_meshes=[5,7,8],final_braces=64,duration_s=.32,dt_s=.00025,fine_dt_s=.000125,limits=dict(brace_material_increment=.02,host_motion=.02,beam_column_peak=.05,beam_column_field=.05,time_motion=.002,time_stress=.005,energy=1e-4,moment_closure=.001),profile=dict(nodes=384,members=384,supports=256,loads=1024,free=768,full=1152,storage_bytes=134217728),scope='Fixed physical frame, complete gravity, payload/joints/supports and signed forcing. Successive discrete differences, not continuum extrapolation or capacity certification.')
def read(root):
 root=Path(root);r=json.loads((root/'summary.json').read_text());seal=r.pop('content_sha256');require(digest(encoded(r))==seal,'Study seal mismatch')
 for name in r['cases']:read_record(root,name)
 r['content_sha256']=seal;return r

def run(native,gravity,root,quick=False,reuse=None):
 root=Path(root).resolve();root.mkdir(parents=True,exist_ok=False);ws=Workspace(root);identity=binding(native);gidentity=gravity_identity(gravity);ws.publish('contract.json',encoded(CONTRACT));cases=[]
 meshes=[(12,5),(16,5),(24,5),(32,5),(48,5),(64,5),(64,7),(64,8)]
 if quick:meshes=[(12,5),(64,8)]
 for brace,beam in meshes:
  s,m=frame(brace,beam);s=weighted(s,m,gravity);q=request(s,m,.00025,.00025 if quick else .32);q.update(brace_geometry='distributed',brace_inertia='linear',section_gravity_m_s2=[0.,-9.80665]);q['factors']=[0.] if quick else q['factors'];cases.append((f'b{brace}-m{beam}-'+('held' if quick else '250us'),s,q))
  if not quick and (brace,beam)==(64,8):
   qfine=request(s,m,.000125,.32);qfine.update(brace_geometry='distributed',brace_inertia='linear',section_gravity_m_s2=[0.,-9.80665]);cases.append(('b64-m8-125us',s,qfine))
   for sign in (-1,0,1):
    ss=copy.deepcopy(s);forces=excitation(ss,5*sign)
    for i,n in enumerate(ss['nodes']):
     if forces[3*i]:ss['loads'].append(dict(id='held-lateral-'+n['id'],kind='nodal',target=n['id'],components=[forces[3*i],0,0,0,0,0],pressure_pa=0.))
    qs=request(ss,m);qs.update(brace_geometry='distributed',brace_inertia='linear',section_gravity_m_s2=[0.,-9.80665],factors=[0.]);cases.append((f'b64-m8-static-{sign:+d}',ss,qs))
 report=dict(schema='structural_scaling_study_v1',native=identity,gravity_native=gidentity,cases={})
 def solve(case):
  name,s,q=case
  if reuse and (Path(reuse)/(name+'-result.json')).exists():
   previous=read_record(reuse,name);require(previous['model_text']==encoded(s).decode() and previous['request_text']==encoded(q).decode() and previous['native']==identity,'Reuse subject/native mismatch');return name,s,q,previous['result'],0,0.
  t=time.perf_counter();r,code=execute(native,s,q);return name,s,q,r,code,time.perf_counter()-t
 with ThreadPoolExecutor(max_workers=2) as pool:
  for name,s,q,r,code,elapsed in pool.map(solve,cases):
   rec=dict(model_text=encoded(s).decode(),request_text=encoded(q).decode(),scene_sha256=digest(encoded(s)),request_sha256=digest(encoded(q)),native=identity,result=r);rec['content_sha256']=digest(encoded(rec));publish_case(root,name,rec)
   report['cases'][name]=dict(status=r['status'],code=code,elapsed_s=elapsed,diagnostic=r.get('diagnostic'),free=r.get('free_coordinates'),full=len(r.get('full_order',[])),peak_m=r.get('peak_incremental_translation_m'));print(name,json.dumps(report['cases'][name]),flush=True)
 report['content_sha256']=digest(encoded(report));ws.publish('summary.json',encoded(report));return report
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--native',type=Path);p.add_argument('--gravity-native',type=Path);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--read',action='store_true');p.add_argument('--quick',action='store_true');p.add_argument('--reuse',type=Path);a=p.parse_args()
 if a.read:print(json.dumps(read(a.workspace),indent=2))
 else:run(a.native,a.gravity_native,a.workspace,a.quick,a.reuse)
