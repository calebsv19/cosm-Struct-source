"""Compose native solves and publish one sealed, solver-free diagnostic report."""
import argparse,json,math,subprocess,tempfile,sys
from pathlib import Path
from braced_frame_assembly import encoded
from loaded_braced_assembly import excitation,read_record
from nonlinear_braced_assembly import identity as nonlinear_identity,execute
from ss4.contracts import decode,digest,require
from ss4.storage import Workspace
from .contract import CONTRACT
from .frame import model,gravity_ledger
from .convergence import compare as convergence
from .modes import compare as modes_compare
from .energy import assess as energy_assess
from .gravity import assess as gravity_assess,complete_nodal_control

def mode_identity(binary):
    binary=Path(binary).resolve();path=binary.parent.parent/'confidence_modes_identity.json';record=decode(path.read_bytes())
    require(digest(binary.read_bytes())==record['binary_sha256'],'Mode probe binary changed')
    require(all(digest(Path(p).read_bytes())==h for p,h in record['inputs'].items()),'Mode probe source changed')
    return dict(binary_sha256=record['binary_sha256'],input_manifest_sha256=digest(path.read_bytes()))

def mode_run(binary,scene,request):
    with tempfile.TemporaryDirectory(prefix='structural-confidence-modes-') as temp:
        p=Path(temp);(p/'model.json').write_bytes(encoded(scene));(p/'request.json').write_bytes(encoded(request));run=subprocess.run([str(Path(binary).resolve()),str(p/'model.json'),str(p/'request.json')],capture_output=True,text=True)
    require(run.returncode in (0,2),'Mode probe process failed: '+run.stderr);return json.loads(run.stdout)

def publish(ws,name,scene,request,binding,result):
    record=dict(scene_sha256=digest(encoded(scene)),request_sha256=digest(encoded(request)),model_text=encoded(scene).decode(),request_text=encoded(request).decode(),native=binding,result=result)
    record['content_sha256']=digest(encoded(record));ws.publish(name+'-result.json',encoded(record));return read_record(ws.root,name)

def existing(ws,name,scene,request,binding):
    if not (ws.root/(name+'-result.json')).exists():return None
    r=read_record(ws.root,name)
    require(r['model_text']==encoded(scene).decode() and r['request_text']==encoded(request).decode() and r['native']['binary_sha256']==binding['binary_sha256'],'Resume subject differs: '+name)
    return r

def read_report(root):
    ws=Workspace(Path(root).resolve());r=decode(ws.read('confidence-report.json',16*1024*1024),16*1024*1024);seal=r.pop('content_sha256');require(digest(encoded(r))==seal,'Confidence report content seal mismatch');require(r.get('schema')=='structural_sim_frame_confidence_v1','Unsupported confidence report schema');r['content_sha256']=seal;return r

def run(nonlin,modal,root,reuse=None,resume=False):
    root=Path(root).resolve();root.mkdir(parents=True,exist_ok=resume);ws=Workspace(root);n_binding=nonlinear_identity(nonlin);m_binding=mode_identity(modal);limits=CONTRACT['limits'];histories={};modal_records={};provenance={}
    sources=list(Path(__file__).parent.glob('*.py'))+[Path(__file__).parents[1]/name for name in ('frame_confidence.py','loaded_braced_assembly.py','braced_frame_assembly.py','braced_frame_connections.py','nonlinear_braced_assembly.py')]
    source_binding={str(p.resolve()):digest(p.read_bytes()) for p in sources};n_binding=dict(n_binding,confidence_source_inputs=source_binding);m_binding=dict(m_binding,confidence_source_inputs=source_binding)
    if (root/'confidence-report.json').exists():
        report=read_report(root);require(report['source_inputs']==source_binding,'Completed analysis source changed; use a fresh workspace');return report
    if (root/'contract.json').exists():require((root/'contract.json').read_bytes()==encoded(CONTRACT),'Resume contract changed')
    else:ws.publish('contract.json',encoded(CONTRACT))
    for mesh in CONTRACT['meshes']+[6]:
        scene,masses=model(mesh);request=dict(excitation=excitation(scene,CONTRACT['excitation_scale']),masses=masses);name='modes-m'+str(mesh)
        record=existing(ws,name,scene,request,m_binding)
        if record is None:
            print('Native modes',mesh,flush=True);r=mode_run(modal,scene,request);record=publish(ws,name,scene,request,m_binding,r)
        modal_records[mesh]=record;r=record['result']
        if mesh in CONTRACT['meshes']:require(r['status']=='completed','Admitted modal mesh refused: '+str(r))
    for mesh in CONTRACT['meshes']:
        scene,masses=model(mesh)
        for dt in (CONTRACT['time_steps_s'] if mesh==4 else [CONTRACT['time_steps_s'][-1]]):
            name=f'history-m{mesh}-{round(dt*1e6)}us';request=dict(excitation=excitation(scene,CONTRACT['excitation_scale']),masses=masses,dt_s=dt,steps=round(CONTRACT['duration_s']/dt),sample_every=round(CONTRACT['sample_interval_s']/dt))
            if reuse is not None and mesh==4:
                old_name=f'braced-large-{round(dt*1e6)}us';record=read_record(reuse,old_name)
                require(record['model_text']==encoded(scene).decode() and record['request_text']==encoded(request).decode(),'Reuse input bytes changed')
                require(record['native']['binary_sha256']==n_binding['binary_sha256'],'Reuse numerical binary changed')
                original=Path(reuse).resolve()/(old_name+'-result.json');provenance[name]=dict(path=str(original),sha256=digest(original.read_bytes()),reused=True)
                print('Reused exact history',name,flush=True)
            else:
                record=existing(ws,name,scene,request,n_binding)
                if record is None:
                    print('Native trajectory',name,flush=True);result,code=execute(nonlin,scene,request);require(code==0 and result['status']=='completed','History stopped: '+str(result.get('diagnostic')));record=publish(ws,name,scene,request,n_binding,result)
                provenance[name]=dict(path=str(root/(name+'-result.json')),sha256=digest((root/(name+'-result.json')).read_bytes()),reused=False)
            histories[mesh,dt]=record
    mesh_results={};mode_results={}
    for coarse,fine in zip(CONTRACT['meshes'],CONTRACT['meshes'][1:]):
        key=f'{coarse}-to-{fine}';mesh_results[key]=convergence(histories[coarse,.00025],histories[fine,.00025],limits,'mesh');mode_results[key]=modes_compare(model(coarse)[0],modal_records[coarse]['result'],model(fine)[0],modal_records[fine]['result'],limits)
    time_results={}
    for coarse,fine in zip(CONTRACT['time_steps_s'],CONTRACT['time_steps_s'][1:]):time_results[f'{coarse}-to-{fine}']=convergence(histories[4,coarse],histories[4,fine],limits,'timestep')
    energies={f'm{m}-{round(dt*1e6)}us':energy_assess(record['result'],limits) for (m,dt),record in histories.items()}
    gravities={}
    for mesh in CONTRACT['meshes']:
        scene,masses=model(mesh);gravities['m'+str(mesh)]=gravity_assess(scene,masses,histories[mesh,.00025]['result']['mass_kg'],gravity_ledger(scene,masses),limits)
    # Separate ordinary-success control, with explicitly labeled nodal weights.
    scene,masses=model(4);scene,ledger=complete_nodal_control(scene,masses,gravity_ledger(scene,masses));request=dict(excitation=excitation(scene,CONTRACT['excitation_scale']),masses=masses,dt_s=.001,steps=500,sample_every=5)
    record=existing(ws,'gravity-complete-control',scene,request,n_binding)
    if record is None:
        result,code=execute(nonlin,scene,request);require(code==0,'Nodal gravity control refused: '+str(result.get('diagnostic')));record=publish(ws,'gravity-complete-control',scene,request,n_binding,result)
    result=record['result']
    if (root/'gravity-control-attribution.json').exists():require((root/'gravity-control-attribution.json').read_bytes()==encoded(ledger),'Gravity control ledger changed')
    else:ws.publish('gravity-control-attribution.json',encoded(ledger))
    gravities['explicit_nodal_weight_control']=gravity_assess(scene,masses,result['mass_kg'],ledger,limits)
    report=dict(schema='structural_sim_frame_confidence_v1',status='assessed_with_warnings',contract=CONTRACT,source_inputs=source_binding,native=dict(nonlinear=n_binding,modes=m_binding),histories=provenance,mesh=mesh_results,time_step=time_results,mode_tracking=mode_results,energy=energies,gravity=gravities,capacity_probe=modal_records[6]['result'],limitations=['Successive solution differences are not continuum error estimates.','Only selected elastic frame, pulse, retained time grid and first12 modes with16-mode bank are assessed.','Mode tracking is about initial loaded equilibrium, not evolving nonlinear modal identity.','Gravity completeness does not validate distributed-load shape or physical calibration.'])
    report['summary']=dict(mesh=mesh_results['4-to-5']['status'],time_step=list(time_results.values())[-1]['status'],mode_tracking=mode_results['4-to-5']['status'],energy='within_tolerances' if all(r['status']=='within_tolerances' for r in energies.values()) else 'needs_attention',gravity=gravities['m4']['status'],capacity='six_elements_per_member_refused' if report['capacity_probe'].get('status')=='refused' else 'six_elements_per_member_admitted')
    latest=mesh_results['4-to-5'];report['summary'].update(mesh_global='within_tolerances' if latest['translation_relative_difference']<=limits['mesh_translation_relative'] else 'needs_refinement',mesh_local_stress='within_tolerances' if latest['maximum_member_stress_relative_difference'] is not None and latest['maximum_member_stress_relative_difference']<=limits['mesh_stress_relative'] else 'needs_refinement')
    curve=[energies[f'm4-{round(dt*1e6)}us']['all_tick_maximum_defect_j'] for dt in CONTRACT['time_steps_s']];report['energy_time_refinement']=dict(defects_j=curve,coarse_to_fine_ratios=[curve[i]/curve[i+1] if curve[i+1]>limits['energy_defect_absolute_j'] else None for i in range(len(curve)-1)],status='decreasing_or_roundoff_floor' if all(curve[i+1]<=curve[i]+limits['energy_defect_absolute_j'] for i in range(len(curve)-1)) else 'needs_attention')
    if report['energy_time_refinement']['status']=='needs_attention':report['summary']['energy']='needs_attention'
    import numpy
    report['diagnostic_runtime']=dict(python=sys.version,numpy=numpy.__version__,executable=sys.executable)
    report['content_sha256']=digest(encoded(report));ws.publish('confidence-report.json',encoded(report));read_report(root)
    from .render import markdown
    ws.publish('REPORT.md',markdown(report).encode());return report

def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--nonlinear-native',type=Path);p.add_argument('--modes-native',type=Path);p.add_argument('--reuse-workspace',type=Path);p.add_argument('--read',action='store_true');p.add_argument('--resume',action='store_true');a=p.parse_args()
    if a.read:r=read_report(a.workspace)
    else:
        if a.nonlinear_native is None or a.modes_native is None:p.error('Run requires both native binaries')
        r=run(a.nonlinear_native,a.modes_native,a.workspace,a.reuse_workspace,a.resume)
    print(json.dumps(r['summary'],indent=2))
