"""Whole-frame quasi-static cases, immutable staging and exact request continuation."""
import tempfile
from pathlib import Path
from ss4.contracts import require, encode, decode, digest, MAX_RESULT
from ss4.native import NativeSession, identity
from ss4.engine import host_identity
from .assembly_contract import specification
from .assembly_preview import preview
from .assembly_cases import cases, physical_result
from .thermal_source import THERMAL_LIMIT

TOTAL_LIMIT = 128*1024*1024

def inputs(ws, path):
    raw = ws.read(path); spec = specification(decode(raw))
    originals = {path: raw, spec['model_path']: ws.read(spec['model_path'])}
    require(digest(originals[spec['model_path']]) == spec['model_sha256'], 'Template differs from pinned bytes', 'input_changed')
    for source in spec['sources']:
        data = ws.read(source['result_path'], THERMAL_LIMIT)
        require(digest(data) == source['result_sha256'], 'Source differs from pinned bytes', 'input_changed')
        originals[source['result_path']] = data
        require(sum(map(len, originals.values())) <= TOTAL_LIMIT, 'Source snapshot byte bound', 'capacity')
    return spec, originals

def run(ws, binary, thermal_binary, path, cancelled=lambda: False):
    from .assembly_reader import read
    require(not cancelled(), 'Assembly cancelled before preparation', 'cancelled')
    spec, originals = inputs(ws, path); base = 'thermal_runs/'+spec['request_id']
    if ws.path(base+'/READY').exists():
        require(ws.read(base+'/request.json') == originals[path], 'Request ID already binds a different assembly', 'conflict')
        return read(ws, spec['request_id'])
    native_identity = identity(binary); host = host_identity()
    prepared = preview(ws, binary, thermal_binary, path, cancelled)
    require(all(ws.read(p, THERMAL_LIMIT) == data for p, data in originals.items()), 'Inputs changed during preparation', 'input_changed')
    model = prepared['model']; traces = {}; files = {'request.json': originals[path], 'template.json': originals[spec['model_path']],
        'model.json': encode(model), 'map.json': encode(prepared['mapping']), 'classification.json': encode(prepared['member_classification']), 'times.json': encode(prepared['times'])}
    for source in spec['sources']:
        data = originals[source['result_path']]; files['source-'+source['id']+'.json'] = data
        traces[source['id']] = decode(data, THERMAL_LIMIT)['payload']['trace']
    selected = cases(spec, traces, prepared['mapping'], model, prepared['times']); snapshots = []; entries = []
    with tempfile.TemporaryDirectory(prefix='.thermal-assembly-run-', dir=ws.root) as td:
        root = Path(td); (root/'model.json').write_bytes(files['model.json'])
        with NativeSession(binary, root) as native:
            for case in selected:
                require(not cancelled(), 'Assembly cancelled before next static case', 'cancelled')
                raw = encode(case['thermal']); (root/'temperature.json').write_bytes(raw)
                result = native.call('spatial_solve', dict(path='model.json', thermal_path='temperature.json', load_factor=spec['load_factor']))
                require(not cancelled(), 'Assembly cancelled after native static case', 'cancelled')
                result = physical_result(result, case['mechanical_only_members'])
                time = {k: case[k] for k in ('case_index', 'time_num', 'time_den', 'sources')}
                snapshot = dict(schema='structural_sim_thermal_assembly_snapshot_v1', **time, result=result,
                    model_sha256=digest(files['model.json']), thermal_sha256=digest(raw), mechanical_only_members=case['mechanical_only_members'],
                    mechanical_load_factor=spec['load_factor'], physical_time_advance=False)
                stem = 'case-'+str(case['case_index']); files[stem+'-thermal.json'] = raw; files[stem+'.json'] = encode(snapshot)
                require(sum(map(len, files.values())) <= TOTAL_LIMIT, 'Assembly output budget', 'capacity')
                entries.append(dict(**time, thermal_path=stem+'-thermal.json', result_path=stem+'.json')); snapshots.append(snapshot)
    require(not cancelled(), 'Assembly cancelled before publication', 'cancelled')
    require(identity(binary) == native_identity and host_identity() == host, 'Structural source changed during assembly run', 'identity_mismatch')
    require(all(ws.read(p, THERMAL_LIMIT) == data for p, data in originals.items()), 'Source changed during assembly run', 'input_changed')
    receipt = dict(schema='structural_sim_thermal_assembly_history_v1', request_id=spec['request_id'], status='completed',
        native=native_identity, host_sha256=host, source_provenance=prepared['sources'], cases=entries,
        files={k:digest(v) for k,v in sorted(files.items())}, physical_time_advance=False,
        neutral_codec='mechanical-only rows have T=Tref=alpha=0 solely for the full-member native input codec; not physical temperatures')
    from .assembly_reader import response
    response(receipt, files, snapshots)
    # Bind immutable intent first. READY is the sole acceptance marker; interrupted
    # publication can only continue under exactly the same receipt and file bytes.
    ws.directory(base); ws.ensure(base+'/receipt.json', encode(receipt))
    for name, raw in files.items(): ws.ensure(base+'/'+name, raw)
    ws.ensure(base+'/READY', (digest(encode(receipt))+'\n').encode())
    return read(ws, spec['request_id'])
