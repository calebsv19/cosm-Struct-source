"""Atomic bounded study publication, reusing the existing mounting lifecycle."""
from pathlib import Path
import shutil
import tempfile
from .author import compile_assembly
from .document import validate
from .observations import background_file, entries_for, reproduce
from .report import summarize,study_result,markdown
from mounting_assembly import run as run_mounting,read as read_mounting
from ss4.bundle import publish_bundle
from ss4.contracts import decode,digest,encode,require


def inputs():
    tools=Path(__file__).resolve().parents[1]
    return {str(p):digest(p.read_bytes()) for p in [tools/'drawer_support.py',*sorted((tools/'drawer').glob('*.py')),
            tools/'review_wrench_record.py',tools/'review_wrench_reference.py',
            tools/'mounting_assembly.py',*sorted((tools/'mounting').glob('*.py')),tools/'ss4/native.py',tools/'ss4/contracts.py']}


def expected_files(d):
    files={'study.json','result.json','REPORT.md'}
    for c in d['configurations']:
        files.update('cases/'+c['id']+'/'+background_file(entry['payload']) for entry,_ in entries_for(d,c['id']))
        files|={'cases/'+c['id']+'/'+name for name in ('assembly.json','model.json','native_result.json','result.json','REPORT.md','manifest.json')}
    return files


def run(case,binary,output):
    case=Path(case).resolve(strict=True);original=case.read_bytes();d=validate(decode(original));source=inputs()
    output=Path(output).absolute();require(not output.exists() and output.parent.is_dir(),'Output must be fresh with existing parent','conflict')
    stage=Path(tempfile.mkdtemp(prefix='.drawer-',dir=output.parent))
    try:
        (stage/'study.json').write_bytes(original);(stage/'cases').mkdir();rows=[];native_identity=None;provenance={}
        for c in d['configurations']:
            assembly=compile_assembly(d,c);path=stage/'assembly-input.json';path.write_bytes(encode(assembly))
            native=run_mounting(path,binary,stage/'cases'/c['id'])
            require(native_identity is None or native_identity==native['identity']['native'],'Mixed native identities during drawer study','identity_mismatch')
            native_identity=native['identity']['native']
            provenance[c['id']]=reproduce(d,c,stage/'cases'/c['id'],native_identity,binary,create=True)
            rows.append(summarize(d,c,assembly,native));path.unlink()
        result=study_result(d,rows);result['identity']=dict(study_sha256=digest(original),adapter_inputs=source,
            native=native_identity)
        result['load_provenance']=provenance
        require(inputs()==source and case.read_bytes()==original,'Drawer source or study changed during execution','identity_mismatch')
        (stage/'result.json').write_bytes(encode(result));(stage/'REPORT.md').write_text(markdown(result))
        files=expected_files(d);require({str(p.relative_to(stage)) for p in stage.rglob('*') if p.is_file()}==files,'Unexpected study output','invalid_result')
        (stage/'manifest.json').write_bytes(encode(dict(schema='structural_sim_drawer_bundle_v1',files={name:digest((stage/name).read_bytes()) for name in sorted(files)})))
        require(not output.exists(),'Output appeared during solve','conflict');publish_bundle(stage, output);return result
    finally:
        if stage.exists():shutil.rmtree(stage)


def read(output,binary=None):
    output=Path(output);d=validate(decode((output/'study.json').read_bytes()));m=decode((output/'manifest.json').read_bytes())
    require(m.get('schema')=='structural_sim_drawer_bundle_v1' and isinstance(m.get('files'),dict) and set(m['files'])==expected_files(d),'Invalid drawer manifest','invalid_result')
    for name,h in m['files'].items():require(digest((output/name).read_bytes())==h,'Drawer bundle digest mismatch: '+name,'identity_mismatch')
    rows=[];native_identity=None;provenance={}
    for c in d['configurations']:
        folder=output/'cases'/c['id'];n=read_mounting(folder);a=compile_assembly(d,c)
        require(encode(a)==(folder/'assembly.json').read_bytes(),'Drawer configuration/model mismatch','identity_mismatch')
        rows.append(summarize(d,c,a,n))
        require(native_identity is None or native_identity==n['identity']['native'],'Mixed native identities in drawer study','identity_mismatch')
        native_identity=n['identity']['native']
        provenance[c['id']]=reproduce(d,c,folder,native_identity,binary)
    result=decode((output/'result.json').read_bytes(),32*1024*1024)
    require(result.get('identity',{}).get('study_sha256')==digest((output/'study.json').read_bytes()) and
            result['identity']['native']==native_identity and result['configurations']==rows,'Drawer result/source mismatch','identity_mismatch')
    if 'load_provenance' in result or d.get('load_entries'):
        require(result.get('load_provenance')==provenance,'Stored load provenance differs from replay','identity_mismatch')
    else:
        # Older bundles did not capture source observations. Enrich only the readback.
        result['load_provenance']=provenance
    return result
