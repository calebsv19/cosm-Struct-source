#!/usr/bin/env python3
"""Brace attachment/payload sensitivity and held-equilibrium vibration scenarios."""
import argparse
import copy
import hashlib
import json
import math
import subprocess
from pathlib import Path
from braced_frame_connections import model as beam_model,modal_summary
from braced_frame_assembly import encoded,static_summary
from ss4.native import NativeSession
from ss4.storage import Workspace
from ss4.contracts import digest,decode,require


def loaded_identity(binary):
    binary=Path(binary).resolve();path=binary.parent.parent/'loaded_identity.json';record=decode(path.read_bytes())
    require(digest(binary.read_bytes())==record['binary_sha256'],'Loaded binary identity mismatch')
    require(all(digest(Path(p).read_bytes())==h for p,h in record['inputs'].items()),'Loaded native source identity changed')
    return dict(binary_sha256=record['binary_sha256'],input_manifest_sha256=digest(path.read_bytes()),
                scenario_source_sha256=digest(Path(__file__).read_bytes()))


def read_record(root,name):
    ws=Workspace(Path(root).resolve());record=decode(ws.read(name+'-result.json',64*1024*1024),64*1024*1024);seal=record.pop('content_sha256')
    require(digest(encoded(record))==seal,'Loaded record content seal mismatch')
    require(digest(record['model_text'].encode())==record['scene_sha256'] and digest(record['request_text'].encode())==record['request_sha256'],'Loaded record input bytes mismatch')
    record['content_sha256']=seal
    return record


def model(attachment='rigid',payload_kg=0.,loading='vertical',braced=True):
    if attachment not in ('rigid','pinned','semi','soft') or not 0<=payload_kg<=1000:
        raise ValueError('Unknown brace attachment or payload outside0..1000kg')
    scene=beam_model(4,braced,loading,'semi');nodes={n['id']:n for n in scene['nodes']}
    if attachment!='rigid':
        ratio=1. if attachment=='semi' else .1
        for level in (1,2):
            for bay in (0,1):
                if not braced:continue
                parent=f'brace-{level}-{bay}'
                first=next(m for m in scene['members'] if m['id']==parent+'-e1')
                last=next(m for m in scene['members'] if m['id']==parent+'-e4')
                a,b=nodes[first['node_a']],nodes[last['node_b']];length=math.hypot(b['x_m']-a['x_m'],b['y_m']-a['y_m'])
                for member,end in ((first,'a'),(last,'b')):
                    old=member['node_'+end];leaf=parent+'-'+end
                    scene['nodes'].append(dict(nodes[old],id=leaf));member['node_'+end]=leaf
                    if attachment=='pinned':
                        scene['connections'].append(dict(id=leaf+'-pin',node_a=old,node_b=leaf,kind='pinned',dof_mask=3,stiffness=[0]*6))
                    else:
                        translation=ratio*200e9*.04*.06/length;rotation=ratio*200e9*.04*.06**3/(12*length)
                        scene['connections'].append(dict(id=leaf+'-elastic',node_a=old,node_b=leaf,kind='elastic',dof_mask=7,stiffness=[translation,translation,rotation,0,0,0]))
    masses=[dict(id=f'payload-{l}-{b}',node=f'n{l}{b}',mass_kg=payload_kg/6,inertia_kg_m2=0) for l in (1,2) for b in range(3)] if payload_kg else []
    if loading in ('vertical','combined'):
        for load in scene['loads']:load['components'][1]-=payload_kg*9.80665/6
    return scene,masses


def excitation(scene,scale=.01):
    return [x for node in scene['nodes'] for x in
        ([150*scale if node['id'].startswith('n1') else 300*scale,0,0]
         if node['id'] in [f'n{l}{b}' for l in (1,2) for b in range(3)] else [0,0,0])]


def native_run(binary,scene,masses,root,name,held_factor=1.,steps=2000,dt=.0005):
    scene=copy.deepcopy(scene)
    for load in scene['loads']:load['components']=[held_factor*x for x in load['components']]
    model_path=root/(name+'-model.json');request_path=root/(name+'-request.json')
    model_path.write_bytes(encoded(scene));request=dict(excitation=excitation(scene),masses=masses,dt_s=dt,steps=steps,sample_every=max(1,math.ceil(steps/200)))
    request_path.write_bytes(encoded(request));process=subprocess.run([str(Path(binary).resolve()),str(model_path),str(request_path)],capture_output=True,text=True)
    result=json.loads(process.stdout)
    return result,process.returncode


def run(native,loaded,workspace,resume=False):
    root=Path(workspace).resolve();root.mkdir(parents=True,exist_ok=resume);linear={};ws=Workspace(root);native_binding=loaded_identity(loaded)
    with NativeSession(native,root) as session:
        for attachment in ('rigid','pinned','semi','soft'):
            for payload in (0.,200.):
                name=f'{attachment}-{int(payload)}kg'
                combined,masses=model(attachment,payload,'combined');lateral,_=model(attachment,payload,'lateral')
                path=root/(name+'-combined.json');path.write_bytes(encoded(combined));static=session.solve(path)
                path=root/(name+'-lateral.json');path.write_bytes(encoded(lateral));base=session.call('dynamic_baseline',dict(path=path.name,masses=masses,mode_count=16))
                static_lateral=session.solve(path)
                linear[name]=dict(combined=static_summary(combined,static),lateral=static_summary(lateral,static_lateral),modal=modal_summary(base,static_lateral),mass_kg=base['mass_kg'])
                print('Linear',name,flush=True)
    loaded_summary={}
    for braced,attachment,payload in [(True,'rigid',0.),(True,'rigid',200.),(True,'soft',200.),(False,'rigid',200.)]:
        scene,masses=model(attachment,payload,'vertical',braced)
        for held in (0.,1.,10.):
            name=f'{"braced" if braced else "unbraced"}-{attachment}-{int(payload)}kg-held{int(held)}'
            print('Loaded',name,flush=True)
            if (root/(name+'-result.json')).exists():
                record=read_record(root,name);expected_scene=copy.deepcopy(scene)
                for load in expected_scene['loads']:load['components']=[held*x for x in load['components']]
                expected_request=dict(excitation=excitation(scene),masses=masses,dt_s=.0005,steps=2000,sample_every=10)
                require(record['model_text']==encoded(expected_scene).decode() and record['request_text']==encoded(expected_request).decode() and record['native']['binary_sha256']==native_binding['binary_sha256'],'Resume subject differs from retained result')
                result=record['result']
            else:
                result,code=native_run(loaded,scene,masses,root,name,held)
                require(code==0 and result['status']=='completed','Loaded scenario refused: '+str(result))
                record=dict(scene_sha256=digest((root/(name+'-model.json')).read_bytes()),request_sha256=digest((root/(name+'-request.json')).read_bytes()),
                    model_text=(root/(name+'-model.json')).read_text(),request_text=(root/(name+'-request.json')).read_text(),native=native_binding,result=result)
                record['content_sha256']=digest(encoded(record));ws.publish(name+'-result.json',encoded(record))
            require(read_record(root,name)['result']['completed_ticks']==2000,'Saved loaded record readback differs')
            loaded_summary[name]=dict(first_frequency_hz=result['modes'][0]['frequency_hz'],peak_incremental_translation_m=result['peak_incremental_translation_m'],held_energy_j=result['held_energy_j'],completed_ticks=result['completed_ticks'],residual_n=result['equilibrium_force_residual_n'])
    summary=dict(linear=linear,loaded=loaded_summary,scope='Eight beam-end semi-rigid springs held fixed; brace attachments and200kg distributed payload varied. Loaded modes/motion are linear perturbations about a nonlinear elastic equilibrium, not nonlinear transient deformation.')
    (root/'summary.json').write_bytes(encoded(summary));return summary


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--native',type=Path);p.add_argument('--loaded-native',type=Path);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--read');p.add_argument('--resume',action='store_true')
    a=p.parse_args()
    if a.read:
        record=read_record(a.workspace,a.read);result=record['result'];print(json.dumps(dict(status=result['status'],completed_ticks=result['completed_ticks'],first_frequency_hz=result['modes'][0]['frequency_hz'],peak_incremental_translation_m=result['peak_incremental_translation_m']),indent=2))
    else:
        if a.native is None or a.loaded_native is None:p.error('Running requires --native and --loaded-native')
        run(a.native,a.loaded_native,a.workspace,a.resume)
