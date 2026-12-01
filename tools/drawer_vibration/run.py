"""Atomic retained modes/histories over existing native spatial owners."""
from pathlib import Path
import shutil
import tempfile
from ss4.bundle import publish_bundle
from ss4.contracts import decode,encode,digest,require
from ss4.native import NativeSession,identity
from .document import validate
from .author import compile_dynamic,baseline_arguments
from .engine import trajectory,mass_gravity_check
from .diagnostics import checks,comparison,peaks,mode_tracks
from .report import markdown
FILES=('assembly.json','model.json','masses.json','static_result.json','baseline.json','trajectories.json','diagnostics.json')


def inputs():
    tools=Path(__file__).resolve().parents[1]
    files=[tools/'drawer_vibration.py',tools/'mounting_assembly.py',*sorted((tools/'drawer_vibration').glob('*.py')),
           *sorted((tools/'drawer').glob('*.py')),*sorted((tools/'mounting').glob('*.py')),tools/'ss4/native.py',tools/'ss4/contracts.py']
    return {str(p):digest(p.read_bytes()) for p in files}


def expected(d):
    return {'study.json','result.json','REPORT.md'}|{'cases/'+c['id']+'/'+f for c in d['static_study']['configurations'] for f in FILES}


def run(case,binary,output):
    case=Path(case).resolve(strict=True);original=case.read_bytes();d=validate(decode(original));source=inputs();native_id=identity(binary)
    output=Path(output).absolute();require(not output.exists() and output.parent.is_dir(),'Output must be fresh with existing parent','conflict')
    stage=Path(tempfile.mkdtemp(prefix='.drawer-vibration-',dir=output.parent))
    try:
        (stage/'study.json').write_bytes(original);(stage/'cases').mkdir();summaries=[];previous=None
        for c in d['static_study']['configurations']:
            folder=stage/'cases'/c['id'];folder.mkdir();a,model,masses=compile_dynamic(d,c)
            for name,value in [('assembly.json',a),('model.json',model),('masses.json',masses)]:
                (folder/name).write_bytes(encode(value))
            path=folder/'model.json'
            with NativeSession(binary,stage) as native:
                require(native.identity==native_id,'Native identity changed','identity_mismatch')
                static=native.solve(path);b=native.call('dynamic_baseline',baseline_arguments(d,path,masses))
                require(max(m['relative_residual'] for m in b['modes'])<=1e-8,'Modal residual exceeds screen','invalid_result')
                require(all(m.get('initial_displacement_admissible',False) for m in b['modes']),'Mode admission failed','invalid_result')
                ledger=mass_gravity_check(d,c,model,masses,b,static)
                traces=[trajectory(native,d,path,model,masses,b,n) for n in d['integration']['step_denominators']]
            require(native.p.returncode==0,'Native exited unsuccessfully','worker_failure')
            integrity=[checks(t) for t in traces];L=d['static_study']['geometry']['drawer_length_m']
            comparisons=[comparison(traces[i],traces[i+1],L) for i in range(2)]
            summary=dict(id=c['id'],extension_m=c['extension_m'],modes=b['modes'],mass_gravity=ledger,
                         integrity=integrity,comparisons=comparisons,peaks=peaks(d,traces[-1]))
            if previous is not None:summary['mode_tracking']=mode_tracks(previous,b,masses)
            previous=b;summaries.append(summary)
            for name,value in [('static_result.json',static),('baseline.json',b),('trajectories.json',traces),('diagnostics.json',summary)]:
                data=encode(value);require(len(data)<=32*1024*1024,'Vibration file exceeds32MiB','capacity');(folder/name).write_bytes(data)
        r=dict(schema='structural_sim_drawer_vibration_result_v1',id=d['id'],configurations=summaries,
            status='selected_temporal_screens_pass' if all(c['comparisons'][-1]['screen']=='pass' for c in summaries) else 'needs_temporal_refinement',
            structural_adequacy='unassessed',service_life='unassessed',
            scope='Held-position small-displacement linear vibration about explicit gravity equilibrium. Stiffness is the existing linear K; no geometric/preload stiffening or nonlinear contact tangent. Newtonian inertia, Rayleigh damping and Newmark stepping remain native-owned.',
            mass_scope='Each moving mass has explicit world-axis COM inertia on a rigidly tied native payload node; gravity is authored once separately. Rail density provides mass/gravity once. Omitted slide/fastener/panel mass is not inferred.',
            damping_scope='Nonnegative global mass/stiffness proportional Rayleigh damping; an assumed numerical screen, not measured joint/pad dissipation or thermal isolation.',
            durability_scope='Motion/transmitted-force sensitivity only. No fatigue, creep, loosening, service spectrum, fastener life, material resistance or physical durability approval.',
            identity=dict(study_sha256=digest(original),adapter_inputs=source,native=native_id))
        require(source==inputs() and case.read_bytes()==original and identity(binary)==native_id,'Source/native drift during study','identity_mismatch')
        (stage/'result.json').write_bytes(encode(r));(stage/'REPORT.md').write_text(markdown(r))
        files=expected(d);require({str(p.relative_to(stage)) for p in stage.rglob('*') if p.is_file()}==files,'Unexpected vibration output','invalid_result')
        require(sum((stage/name).stat().st_size for name in files)<=128*1024*1024,'Vibration bundle exceeds128MiB','capacity')
        (stage/'manifest.json').write_bytes(encode(dict(schema='structural_sim_drawer_vibration_bundle_v1',files={name:digest((stage/name).read_bytes()) for name in sorted(files)})))
        require(not output.exists(),'Output appeared during solve','conflict');publish_bundle(stage, output);return r
    finally:
        if stage.exists():shutil.rmtree(stage)


def read(output):
    output=Path(output);d=validate(decode((output/'study.json').read_bytes()));m=decode((output/'manifest.json').read_bytes())
    require(m.get('schema')=='structural_sim_drawer_vibration_bundle_v1' and isinstance(m.get('files'),dict) and set(m['files'])==expected(d),'Invalid vibration manifest','invalid_result')
    for name,h in m['files'].items():require(digest((output/name).read_bytes())==h,'Vibration digest mismatch: '+name,'identity_mismatch')
    r=decode((output/'result.json').read_bytes(),32*1024*1024)
    require(r['identity']['study_sha256']==digest((output/'study.json').read_bytes()),'Vibration study identity mismatch','identity_mismatch')
    for c,s in zip(d['static_study']['configurations'],r['configurations']):
        folder=output/'cases'/c['id'];a,model,masses=compile_dynamic(d,c)
        for name,value in [('assembly.json',a),('model.json',model),('masses.json',masses)]:
            require((folder/name).read_bytes()==encode(value),'Vibration model binding mismatch','identity_mismatch')
        require(decode((folder/'diagnostics.json').read_bytes())==s,'Vibration summary binding mismatch','identity_mismatch')
    return r
