#!/usr/bin/env python3
"""Finite-amplitude headless development workflow with sealed offline histories."""
import argparse,json,math,subprocess
from pathlib import Path
from loaded_braced_assembly import model,excitation,read_record
from braced_frame_assembly import encoded
from ss4.storage import Workspace
from ss4.contracts import decode,digest,require

CASES={'braced-small':(True,'soft',.01),'braced-full':(True,'soft',1.),
       'braced-large':(True,'soft',50.),'unbraced-large':(False,'rigid',10.)}

def identity(binary):
    binary=Path(binary).resolve();path=binary.parent.parent/'nonlinear_identity.json';record=decode(path.read_bytes())
    require(digest(binary.read_bytes())==record['binary_sha256'],'Nonlinear binary identity mismatch')
    require(all(digest(Path(p).read_bytes())==h for p,h in record['inputs'].items()),'Nonlinear source identity changed')
    return dict(binary_sha256=record['binary_sha256'],input_manifest_sha256=digest(path.read_bytes()),scenario_source_sha256=digest(Path(__file__).read_bytes()))

def execute(binary,scene,request):
    import tempfile
    with tempfile.TemporaryDirectory(prefix='structural-nonlinear-input-') as scratch:
        root=Path(scratch);(root/'model.json').write_bytes(encoded(scene));(root/'request.json').write_bytes(encoded(request))
        p=subprocess.run([str(Path(binary).resolve()),str(root/'model.json'),str(root/'request.json')],capture_output=True,text=True)
    require(p.returncode in (0,2,3),'Native process failed: '+p.stderr)
    return json.loads(p.stdout),p.returncode

def run(binary,root):
    root=Path(root).resolve();root.mkdir(parents=True,exist_ok=False);ws=Workspace(root);binding=identity(binary);summary={}
    for name,(braced,attachment,scale) in CASES.items():
        scene,masses=model(attachment,200,'vertical',braced)
        for dt in ((.001,.0005,.00025) if name.endswith('large') else (.00025,)):
            key=name+'-'+str(round(dt*1e6))+'us';request=dict(excitation=excitation(scene,scale),masses=masses,dt_s=dt,steps=round(.5/dt),sample_every=round(.005/dt))
            result,code=execute(binary,scene,request);require(code==0 and result['status']=='completed','Nonlinear case stopped: '+str(result.get('diagnostic')))
            record=dict(scene_sha256=digest(encoded(scene)),request_sha256=digest(encoded(request)),model_text=encoded(scene).decode(),request_text=encoded(request).decode(),native=binding,result=result)
            record['content_sha256']=digest(encoded(record));ws.publish(key+'-result.json',encoded(record));read_record(root,key)
            summary[key]={k:result[k] for k in ('status','completed_ticks','peak_incremental_translation_m','peak_member_end_stress_pa','peak_joint_moment_nm','maximum_energy_defect_j')}
            print(key,summary[key],flush=True)
    ws.publish('summary.json',encoded(summary));return summary

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--native',type=Path);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--read');a=p.parse_args()
    if a.read:
        r=read_record(a.workspace,a.read)['result'];print(json.dumps({k:r[k] for k in ('status','completed_ticks','peak_incremental_translation_m','peak_member_end_stress_pa','diagnostic')},indent=2))
    else:
        if a.native is None:p.error('Running requires --native')
        run(a.native,a.workspace)
