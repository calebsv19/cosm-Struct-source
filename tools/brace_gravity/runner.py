import argparse,json,sys,tempfile,subprocess
from pathlib import Path
import numpy as np
from braced_frame_assembly import encoded
from loaded_braced_assembly import excitation,read_record
from nonlinear_braced_assembly import identity as nonlinear_identity,execute
from confidence.runner import mode_identity,mode_run,publish,existing
from confidence.contract import CONTRACT
from confidence.energy import assess as energy
from confidence.gravity import assess as gravity
from confidence.modes import compare as modes
from ss4.contracts import digest,decode,require
from ss4.storage import Workspace
from .author import mesh,identity,project,apply,PROFILES
from .analysis import compare_loaded
from .recovery import recover

def read(root):
    r=decode(Workspace(Path(root).resolve()).read('assessment.json',16*1024*1024),16*1024*1024);seal=r.pop('content_sha256');require(digest(encoded(r))==seal and r['schema']=='structural_sim_brace_gravity_assessment_v1','Assessment seal/schema mismatch');r['content_sha256']=seal;return r

def run(nonlin,modal,compiler,root,resume=False):
    root=Path(root).resolve();root.mkdir(parents=True,exist_ok=resume);ws=Workspace(root);bindings=dict(nonlinear=nonlinear_identity(nonlin),modes=mode_identity(modal),gravity=identity(compiler));limits=CONTRACT['limits']
    source_paths=list(Path(__file__).parent.glob('*.py'))+list((Path(__file__).parents[1]/'confidence').glob('*.py'))+[Path(__file__).parents[1]/'brace_gravity.py'];sources={str(p.resolve()):digest(p.read_bytes()) for p in source_paths}
    contract=dict(schema='structural_sim_upper_brace_gravity_contract_v1',upper_brace_elements=list(PROFILES),other_parent_elements=5,dt_s=[.001,.0005,.00025],duration_s=.5,sample_interval_s=.005,excitation_scale=50.,limits=limits,gravity_law='Reference-Hermite consistent member self-weight compiled by core_structural; explicit payload weight and independent floor loads retained.',recovery='Raw native constitutive end stress AND reference-gravity bubble section stress; both must meet original tolerance; fixed-reference inertia remains.')
    if (root/'assessment.json').exists():
        report=read(root);require(report['source_inputs']==sources,'Completed analysis source changed; use fresh workspace');require(report['native']==bindings,'Completed native identity changed; use fresh workspace');return report
    if (root/'contract.json').exists():require((root/'contract.json').read_bytes()==encoded(contract),'Resume contract changed')
    else:ws.publish('contract.json',encoded(contract))
    models={};projections={};ledgers={};metadata={};histories={};banks={}
    for upper in PROFILES:
        base,masses=mesh(upper);name=f'projection-u{upper}';request=dict(gravity_m_s2=[0,-9.80665,0]);r=existing(ws,name,base,request,bindings['gravity'])
        if r is None:
            print('Compile member gravity',upper,flush=True);r=publish(ws,name,base,request,bindings['gravity'],project(compiler,base))
        projection=r['result'];scene,ledger,meta=apply(base,masses,projection);models[upper]=(scene,masses);projections[upper]=projection;ledgers[upper]=ledger;metadata[upper]=meta
        request=dict(excitation=excitation(scene,50),masses=masses);name=f'modes-u{upper}';r=existing(ws,name,scene,request,bindings['modes'])
        if r is None:
            print('Loaded gravity modes',upper,flush=True);r=publish(ws,name,scene,request,bindings['modes'],mode_run(modal,scene,request))
        require(r['result']['status']=='completed','Loaded modal case refused');banks[upper]=r['result']
        for dt in ([.001,.0005,.00025] if upper==10 else [.00025]):
            request=dict(excitation=excitation(scene,50),masses=masses,dt_s=dt,steps=round(.5/dt),sample_every=round(.005/dt));name=f'history-u{upper}-{round(dt*1e6)}us';r=existing(ws,name,scene,request,bindings['nonlinear'])
            if r is None:
                print('Loaded gravity trajectory',upper,dt,flush=True);result,code=execute(nonlin,scene,request);require(code==0,'Trajectory refused: '+str(result.get('diagnostic')));r=publish(ws,name,scene,request,bindings['nonlinear'],result)
            histories[upper,dt]=r
    mesh_results={};mode_results={}
    for a,b in zip(PROFILES,PROFILES[1:]):
        k=f'{a}-to-{b}';mesh_results[k]=compare_loaded(histories[a,.00025],histories[b,.00025],projections[a],projections[b],limits,'mesh');mode_results[k]=modes(models[a][0],banks[a],models[b][0],banks[b],limits)
    time_results={}
    for a,b in ((.001,.0005),(.0005,.00025)):time_results[f'{a}-to-{b}']=compare_loaded(histories[10,a],histories[10,b],projections[10],projections[10],limits,'timestep')
    energy_results={f'u{u}-{round(dt*1e6)}us':energy(r['result'],limits) for (u,dt),r in histories.items()};gravity_results={str(u):gravity(models[u][0],models[u][1],histories[u,.00025]['result']['mass_kg'],ledgers[u],limits) for u in PROFILES}
    enhanced,section=recover(models[10][0],histories[10,.00025]['result'],projections[10]);last=mesh_results['9-to-10'];energy_curve=[histories[10,dt]['result']['maximum_energy_defect_j'] for dt in (.001,.0005,.00025)]
    report=dict(schema='structural_sim_brace_gravity_assessment_v1',contract=contract,source_inputs=sources,native=bindings,mesh=mesh_results,time_step=time_results,mode_tracking=mode_results,energy=energy_results,gravity=gravity_results,recovery=section,energy_refinement=dict(defects_j=energy_curve,coarse_to_fine_ratios=[energy_curve[i]/energy_curve[i+1] for i in (0,1)]),free_coordinates={str(u):banks[u]['free_coordinates'] for u in PROFILES},member_gravity_projection=metadata,history_bindings={f'u{u}-{round(dt*1e6)}us':dict(path=str(root/f'history-u{u}-{round(dt*1e6)}us-result.json'),content_sha256=r['content_sha256']) for (u,dt),r in histories.items()},runtime=dict(python=sys.version,numpy=np.__version__),limitations=['Selected successive discrete differences, not continuum/capacity calibration.','Gravity-enhanced recovery adds the reference uniform-load particular solution; dynamic inertia bubbles and rotating/deformation-dependent inertia remain outside scope.','Initial loaded modes only; between-sample extrema, slack/buckling/plastic/collapse behavior are unqualified.'])
    report['summary']=dict(mesh=last['status'],previous_mesh_pair=mesh_results['7-to-9']['status'],time_step=time_results['0.0005-to-0.00025']['status'],modes=mode_results['9-to-10']['status'],energy='within_tolerances' if all(v['status']=='within_tolerances' for v in energy_results.values()) else 'needs_attention',gravity='complete' if all(v['status']=='complete' for v in gravity_results.values()) else 'needs_attention',capacity='within_existing_256_free_limit',finest_free_coordinates=banks[10]['free_coordinates'])
    report['content_sha256']=digest(encoded(report));ws.publish('assessment.json',encoded(report));read(root)
    from .render import markdown
    ws.publish('REPORT.md',markdown(report).encode());return report

def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--nonlinear-native',type=Path);p.add_argument('--modes-native',type=Path);p.add_argument('--gravity-native',type=Path);p.add_argument('--resume',action='store_true');p.add_argument('--read',action='store_true');a=p.parse_args()
    if a.read:r=read(a.workspace)
    else:
        if any(v is None for v in (a.nonlinear_native,a.modes_native,a.gravity_native)):p.error('Run requires all three native binaries')
        r=run(a.nonlinear_native,a.modes_native,a.gravity_native,a.workspace,a.resume)
    print(json.dumps(r['summary'],indent=2))
