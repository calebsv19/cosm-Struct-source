#!/usr/bin/env python3
"""Bounded spatial study of the same recovered-stress braced frame."""
import argparse
import concurrent.futures
import copy
import json
from pathlib import Path
from axial_brace_inertia import condense_rotations
from brace_gravity.author import identity as gravity_identity
from braced_frame_assembly import encoded
from loaded_braced_assembly import excitation,read_record
from nonlinear_braced_assembly import execute
from section_mesh_diagnostics import LIMITS,compare,integrity,parent_peaks
from slack_braces import binding,model,request,weighted
from transient_sections import read as read_baseline
from ss4.contracts import digest,require
from ss4.storage import Workspace

CONTRACT=dict(meshes=[5,6,7,8],dynamic_dt_s=.00025,time_check_meshes=[7,8],time_check_dt_s=.000125,duration_s=.32,excitation_scale=5.,gravity_m_s2=[0.,-9.80665],maximum_free_coordinates=256,limits=LIMITS,scope='Uniform beam/column refinement only. Axial braces remain single elements; physical members, payload, joints, loads, inertia and switching law fixed. Successive differences are not extrapolated continuum error bounds.')


def authored(gravity,segments):
    scene,masses=model(segments);scene=condense_rotations(weighted(scene,masses,gravity),masses);return scene,masses


def cases(scene,masses):
    out={}
    for sign in (-1,0,1):
        s=copy.deepcopy(scene);forces=excitation(s,5*sign)
        for i,node in enumerate(s['nodes']):
            if forces[3*i]:s['loads'].append(dict(id='held-lateral-'+node['id'],target=node['id'],kind='nodal',components=[forces[3*i],0,0,0,0,0],pressure_pa=0.))
        q=request(s,masses);q['factors']=[0.];out[f'static-{sign:+d}']=(s,q)
    out['vibration-250us']=(scene,request(scene,masses,.00025,.32))
    for s,q in out.values():q.update(brace_inertia='linear',section_gravity_m_s2=[0.,-9.80665])
    return out


def gather(root,report):
    records={}
    for name,entry in report['records'].items():
        record=read_record(report['baseline_root'] if entry['origin']=='baseline' else root,entry['name']);require(record['content_sha256']==entry['content_sha256'],'Spatial record identity mismatch');records[name]=record
    return records


def assessment(records):
    mesh={}
    for coarse,fine in [(5,6),(6,7),(7,8)]:
        mesh[f'{coarse}_{fine}']={name:compare(records[f'm{coarse}-{name}'],records[f'm{fine}-{name}']) for name in ['static--1','static-+0','static-+1','vibration-250us']}
    time={str(n):compare(records[f'm{n}-vibration-250us'],records[f'm{n}-vibration-125us'],'time') for n in [7,8]}
    checks={name:integrity(record) for name,record in records.items()};last=mesh['7_8'];spatial=all(v['status']=='within_tolerance' for v in last.values());temporal=all(v['status']=='within_tolerance' for v in time.values());good=all(v['status']=='within_tolerance' for v in checks.values())
    return dict(status='selected_spatial_time_screens_pass' if spatial and temporal and good else 'needs_refinement',mesh=mesh,time=time,integrity=checks,finest_parent_peaks=parent_peaks(records['m8-vibration-125us']),scope=CONTRACT['scope'])


def read(root):
    root=Path(root).resolve();report=json.loads((root/'summary.json').read_text());seal=report.pop('content_sha256');require(digest(encoded(report))==seal,'Spatial summary seal mismatch');gather(root,report);report['content_sha256']=seal;return report


def run(binary,gravity,baseline,root):
    native=binding(binary);gb=gravity_identity(gravity);prior=read_baseline(baseline);root=Path(root).resolve();root.mkdir(parents=True,exist_ok=False);ws=Workspace(root)
    # Bind the limits before evaluating any selected comparison.
    ws.publish('contract.json',encoded(CONTRACT));report=dict(schema='structural_sim_section_mesh_study_v1',contract=CONTRACT,native=native,gravity_native=gb,baseline_root=str(Path(baseline).resolve()),baseline_summary_sha256=prior['content_sha256'],records={},source_inputs={str(Path(__file__).resolve()):digest(Path(__file__).read_bytes()),str(Path(__file__).with_name('section_mesh_diagnostics.py').resolve()):digest(Path(__file__).with_name('section_mesh_diagnostics.py').read_bytes())})
    records={};tasks=[]
    for n in CONTRACT['meshes']:
        scene,masses=authored(gravity,n);authored_cases=cases(scene,masses)
        for name,(s,q) in authored_cases.items():
            label=f'm{n}-{name}'
            if n==5:
                record=read_record(baseline,name);require(json.loads(record['model_text'])==s and json.loads(record['request_text'])==q,'Reauthored five-element baseline differs');report['records'][label]=dict(origin='baseline',name=name,content_sha256=record['content_sha256']);records[label]=record
            else:tasks.append((label,s,q))
        if n in CONTRACT['time_check_meshes']:
            q=request(scene,masses,.000125,.32);q.update(brace_inertia='linear',section_gravity_m_s2=[0.,-9.80665]);tasks.append((f'm{n}-vibration-125us',scene,q))
    def solve(task):
        name,s,q=task;r,code=execute(binary,s,q);require(code==0,'Spatial case failed '+name+': '+r.get('diagnostic',''))
        record=dict(scene_sha256=digest(encoded(s)),request_sha256=digest(encoded(q)),model_text=encoded(s).decode(),request_text=encoded(q).decode(),native=native,result=r);record['content_sha256']=digest(encoded(record));return name,record
    # Two deterministic local native processes; no agents or external jobs.
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        futures=[pool.submit(solve,task) for task in tasks]
        for future in concurrent.futures.as_completed(futures):
            name,record=future.result();ws.publish(name+'-result.json',encoded(record));records[name]=read_record(root,name);report['records'][name]=dict(origin='local',name=name,content_sha256=record['content_sha256']);peak=max(parent_peaks(record).values(),key=lambda x:x['maximum_stress_pa']);print(name,json.dumps(dict(free=record['result']['free_coordinates'],peak=peak['maximum_stress_pa'],parent=peak['parent'],station=peak['parent_station'],time=peak['stress_time_s'])),flush=True)
    # A single bounded admission probe documents the next uniform-mesh limit.
    scene,masses=authored(gravity,9);q=request(scene,masses);q.update(brace_inertia='linear',section_gravity_m_s2=[0.,-9.80665]);refusal,code=execute(binary,scene,q);require(code==2 and '256' in refusal.get('diagnostic',''),'Nine-element capacity boundary did not refuse as expected');ws.publish('capacity-9.json',encoded(dict(predicted_free_coordinates=282,status='refused',result=refusal)))
    report['assessment']=assessment(records);report['content_sha256']=digest(encoded(report));ws.publish('summary.json',encoded(report));read(root);print(json.dumps(dict(status=report['assessment']['status'],time=report['assessment']['time']),indent=2));return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--native',type=Path);p.add_argument('--gravity-native',type=Path);p.add_argument('--baseline',type=Path);p.add_argument('--workspace',required=True,type=Path);p.add_argument('--read',action='store_true');a=p.parse_args()
    if a.read:print(json.dumps(read(a.workspace),indent=2))
    else:
        if a.native is None or a.gravity_native is None or a.baseline is None:p.error('Run needs both native runtimes and sealed section baseline')
        run(a.native,a.gravity_native,a.baseline,a.workspace)
