"""Validated assembly preparation only. No equilibrium solve or durable publication."""
import tempfile
from pathlib import Path
from ss4.contracts import require, decode, encode, digest, MAX_RESULT
from ss4.native import NativeSession
from .assembly_contract import specification
from .assembly_time import join
from .assembly_topology import derive
from .thermal_source import validate, THERMAL_LIMIT


def preview(ws, binary, thermal_binary, path, cancelled=lambda: False):
    raw = ws.read(path); spec = specification(decode(raw))
    model_raw = ws.read(spec['model_path'])
    require(digest(model_raw) == spec['model_sha256'], 'Structural template differs from pinned bytes', 'input_changed')
    originals = {spec['model_path']: model_raw}; traces = {}; sources = []; total = len(raw)+len(model_raw)
    with tempfile.TemporaryDirectory(prefix='.thermal-assembly-preview-', dir=ws.root) as td:
        root = Path(td)
        for source in spec['sources']:
            require(not cancelled(), 'Assembly cancelled before source validation', 'cancelled')
            data = ws.read(source['result_path'], THERMAL_LIMIT); total += len(data)
            require(total <= 128*1024*1024, 'Aggregate source snapshot byte bound', 'capacity')
            require(digest(data) == source['result_sha256'], 'Thermal source differs from pinned bytes', 'input_changed')
            child = root/source['id']; child.mkdir()
            trace, validator = validate(data, thermal_binary, child, source)
            spatial = trace['spatial']
            require(spatial['assembly_id'] == source['assembly_id'] and spatial['axis'] == source['axis'] and
                    spatial['coordinate_unit'] == 'm' and spatial['temperature_unit'] == 'K', 'Source assembly/axis/unit mismatch')
            require(encode(spatial['cells']) == encode(source['cells']), 'Source cell coverage/provenance changed', 'input_changed')
            cells = spatial['cells']; previous = 0
            require(len({c['cell_id'] for c in cells}) == len(cells), 'Duplicate source cell')
            for cell in cells:
                require(cell['begin_m'] == previous and cell['end_m'] > previous, 'Contiguous increasing source cells required')
                previous = cell['end_m']
            traces[source['id']] = trace; originals[source['result_path']] = data
            sources.append(dict(id=source['id'], result_sha256=digest(data), engine=trace['engine'],
                                scenario_digest_fnv1a64=trace['scenario_digest_fnv1a64'], assembly_id=spatial['assembly_id'], validator=validator))
        require(not cancelled(), 'Assembly cancelled after source validation', 'cancelled')
        times = join(spec, traces)
        model = decode(model_raw)
        # The same descriptor owner validates authored and derived geometry; no solve call.
        with NativeSession(binary, root) as native:
            (root/'template.json').write_bytes(model_raw)
            native.call('spatial_validate', dict(path='template.json'))
            derived, mapping, classes = derive(model, traces, spec)
            model_bytes = encode(derived); require(len(model_bytes) <= 1024*1024, 'Derived model byte bound', 'capacity')
            (root/'model.json').write_bytes(model_bytes)
            native.call('spatial_validate', dict(path='model.json'))
        for row in mapping:
            trace = traces[row['source_id']]
            for time in times:
                sample = next(x['sample'] for x in time['sources'] if x['source_id'] == row['source_id'])
                t = float.fromhex(trace['samples'][sample][row['source_cell_index']])
                strain = row['expansion_per_k']*(t-row['stress_free_temperature_k'])
                require(abs(strain) <= .01, 'Mapped thermal strain exceeds small-strain admission')
        require(ws.read(path) == raw and all(ws.read(p, THERMAL_LIMIT) == data for p,data in originals.items()),
                'Inputs changed during assembly preparation', 'input_changed')
        result = dict(schema='structural_sim_thermal_assembly_preview_v1', request_id=spec['request_id'],
                      request_sha256=digest(raw), template_sha256=digest(model_raw), sources=sources,
                      model=derived, model_sha256=digest(model_bytes), mapping=mapping, member_classification=classes,
                      times=times, physical_time_advance=False, numerical_admission=False, execution_available=True,
                      scope='native-validated source/time/topology preparation only; run_thermal_history performs independent static cases')
        require(len(encode(result)) <= MAX_RESULT, 'Assembly preview output bound', 'capacity')
        return result
