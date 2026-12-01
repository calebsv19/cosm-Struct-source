"""Atomic, hash-bound native comparisons and binary-free retained readback."""
from pathlib import Path
import shutil
import tempfile
from mounting.document import compile_model
from mounting.report import summarize
from ss4.bundle import publish_bundle
from ss4.contracts import closed, decode, digest, encode, require
from ss4.native import NativeSession, identity
from .document import validate, thermal_input
from .report import comparison, markdown, metrics


def adapter_identity():
    root = Path(__file__).resolve().parents[1]
    paths = [root/'design_comparison.py', *sorted((root/'design_comparison').glob('*.py')),
             *sorted((root/'mounting').glob('*.py')), root/'ss4/native.py', root/'ss4/contracts.py']
    return {str(p): digest(p.read_bytes()) for p in paths}


def sources(d, root):
    result = {}
    for name, spec in [('geometry.json', d['geometry'])]+[(v['id']+'.thermal_source.json', v['thermal_source']) for v in d['variants'] if 'thermal_source' in v]:
        p = Path(spec['path'])
        if not p.is_absolute(): p = root/p
        # Bounded strict JSON source read; never dereference paths found within it.
        require(p.is_file(), 'Source must be a regular file', 'invalid_model')
        with p.open('rb') as f: raw = f.read(1024*1024+1)
        require(digest(raw) == spec['sha256'], 'Source revision digest mismatch: '+str(p), 'identity_mismatch')
        decode(raw); result[name] = raw
    return result


def prepare(d, saved):
    validate(d)
    g = decode(saved['geometry.json'])
    closed(g, ('schema', 'reference', 'entities', 'geometry'))
    require(g['schema'] == 'structural_sim_geometry_reference_v1' and g['reference'] == d['variants'][0]['assembly']['reference'],
            'Geometry reference revision/frame mismatch', 'identity_mismatch')
    require(isinstance(g['entities'], list) and 1 <= len(g['entities']) <= 128 and all(isinstance(x,str) and x for x in g['entities']) and
            len(g['entities']) == len(set(g['entities'])), 'Invalid geometry entity catalog', 'invalid_model')
    require(isinstance(g['geometry'], dict), 'Geometry export must be an explicit object', 'invalid_model')
    models = {}; thermal = {}
    for v in d['variants']:
        require(all(x['source_entity'] in g['entities'] for x in v['geometry_links']), 'Unknown source geometry entity', 'identity_mismatch')
        models[v['id']] = compile_model(v['assembly'])
        if 'thermal_source' in v:
            thermal[v['id']] = thermal_input(decode(saved[v['id']+'.thermal_source.json']), v['assembly'])
    return models, thermal


def expected_files(d):
    files = {'request.json', 'geometry.json', 'result.json', 'REPORT.md', 'adapter_identity.json'}
    for v in d['variants']:
        files |= {v['id']+'.model.json', v['id']+'.mechanical.json'}
        if 'thermal_source' in v:
            files |= {v['id']+'.thermal_source.json', v['id']+'.thermal_input.json', v['id']+'.thermal.json'}
    return files


def fingerprint(raw):
    # Match the retained core_base seed; SHA-256 remains the bundle identity.
    h = 1469598103934665603
    for byte in raw: h = ((h ^ byte)*1099511628211) & ((1 << 64)-1)
    return '%016x'%h


def derive(d, models, raws, native, hashes, saved):
    rows = []
    for v in d['variants']:
        key = v['id']; m = models[key]
        for kind in ['mechanical']+(['thermal'] if 'thermal_source' in v else []):
            raw = raws[key+'.'+kind+'.json']
            require(raw.get('core_version') == native['core_version'] and
                    raw.get('input_fingerprint_fnv1a64') == fingerprint(encode(m)),
                    'Native result/model identity mismatch', 'identity_mismatch')
        mechanical = summarize(v['assembly'], m, raws[key+'.mechanical.json'])
        thermal = None
        if 'thermal_source' in v:
            raw = raws[key+'.thermal.json']
            require(raw.get('thermal_input_fingerprint_fnv1a64') == fingerprint(encode(thermal_input(decode(saved[key+'.thermal_source.json']), v['assembly']))),
                    'Native thermal input identity mismatch', 'identity_mismatch')
            require(raw.get('prescribed_thermal_strain') is True, 'Native did not apply thermal strain', 'invalid_result')
            thermal = summarize(v['assembly'], m, raw)
        row = metrics(v, m, mechanical, thermal)
        if thermal is not None:
            a = {n['id']: n for n in mechanical['nodes']}
            import math
            row['thermal_increment_maximum_nodal_translation_m'] = max(math.dist(n['displacement'][:3], a[n['id']]['displacement'][:3]) for n in thermal['nodes'])
            row['thermal_interface_evidence'] = decode(saved[key+'.thermal_source.json'])
        rows.append(row)
    return comparison(d, rows, native, hashes)


def run(request, binary, output):
    request = Path(request).resolve(strict=True)
    original = request.read_bytes(); d = validate(decode(original))
    saved = sources(d, request.parent); models, thermal = prepare(d, saved)
    adapters = adapter_identity(); ni = identity(binary)
    output = Path(output).absolute()
    require(not output.exists() and output.parent.is_dir(), 'Output must be fresh with an existing parent', 'conflict')
    stage = Path(tempfile.mkdtemp(prefix='.design-', dir=output.parent))
    try:
        (stage/'request.json').write_bytes(original)
        (stage/'adapter_identity.json').write_bytes(encode(adapters))
        for name, raw in saved.items(): (stage/name).write_bytes(raw)
        raws = {}
        with NativeSession(binary, stage) as owner:
            for v in d['variants']:
                key = v['id']; path = stage/(key+'.model.json'); path.write_bytes(encode(models[key]))
                raws[key+'.mechanical.json'] = owner.solve(path)
                if key in thermal:
                    tp = stage/(key+'.thermal_input.json'); tp.write_bytes(encode(thermal[key]))
                    raws[key+'.thermal.json'] = owner.call('spatial_solve', dict(path=str(path), thermal_path=str(tp)))
        require(owner.p.returncode == 0 and identity(binary) == ni and adapters == adapter_identity(),
                'Native/adapter changed during study', 'identity_mismatch')
        require(sources(d, request.parent) == saved and request.read_bytes() == original,
                'Input source changed during study', 'identity_mismatch')
        for name, raw in raws.items(): (stage/name).write_bytes(encode(raw))
        hashes = {name: digest(raw) for name, raw in saved.items()}
        result = derive(d, models, raws, ni, hashes, saved)
        (stage/'result.json').write_bytes(encode(result)); (stage/'REPORT.md').write_text(markdown(result))
        require({p.name for p in stage.iterdir()} == expected_files(d), 'Incomplete comparison bundle', 'invalid_result')
        manifest = dict(schema='structural_sim_design_comparison_bundle_v1', files={p.name: digest(p.read_bytes()) for p in stage.iterdir()})
        (stage/'manifest.json').write_bytes(encode(manifest))
        read(stage)
        require(not output.exists(), 'Output appeared during study', 'conflict')
        publish_bundle(stage, output)
        return result
    finally:
        if stage.exists(): shutil.rmtree(stage)


def read(output):
    output = Path(output)
    manifest = decode((output/'manifest.json').read_bytes())
    closed(manifest, ('schema','files'))
    require(manifest['schema'] == 'structural_sim_design_comparison_bundle_v1' and isinstance(manifest['files'],dict), 'Invalid comparison manifest', 'invalid_result')
    # Check names before any manifest-controlled access.
    require(all(Path(n).name == n and n not in ('.','..') for n in manifest['files']), 'Unsafe bundle name', 'invalid_result')
    for name, sha in manifest['files'].items():
        require(digest((output/name).read_bytes()) == sha, 'Comparison digest mismatch: '+name, 'identity_mismatch')
    d = validate(decode((output/'request.json').read_bytes()))
    require(set(manifest['files']) == expected_files(d), 'Incomplete comparison manifest', 'invalid_result')
    saved = {name: (output/name).read_bytes() for name in ['geometry.json']+[v['id']+'.thermal_source.json' for v in d['variants'] if 'thermal_source' in v]}
    for name, spec in [('geometry.json', d['geometry'])]+[(v['id']+'.thermal_source.json', v['thermal_source']) for v in d['variants'] if 'thermal_source' in v]:
        require(digest(saved[name]) == spec['sha256'], 'Saved source/reference mismatch', 'identity_mismatch')
    models, thermal = prepare(d, saved)
    raws = {}
    for v in d['variants']:
        key = v['id']
        require((output/(key+'.model.json')).read_bytes() == encode(models[key]), 'Saved model differs from design', 'identity_mismatch')
        for kind in ['mechanical']+(['thermal'] if key in thermal else []):
            raws[key+'.'+kind+'.json'] = decode((output/(key+'.'+kind+'.json')).read_bytes(), 32*1024*1024)
        if key in thermal:
            require((output/(key+'.thermal_input.json')).read_bytes() == encode(thermal[key]), 'Saved thermal mapping differs', 'identity_mismatch')
    r = decode((output/'result.json').read_bytes(), 32*1024*1024)
    derived = derive(d, models, raws, r['native'], {name: digest(raw) for name,raw in saved.items()}, saved)
    require(r == derived and (output/'REPORT.md').read_text() == markdown(r), 'Saved report/result differs from native fields', 'identity_mismatch')
    return r
