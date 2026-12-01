"""Frozen thermal inspection. Receipt admission stays in history.read; no solver calls.
The spatial frame adapter is shared with the native viewer, not a second recovery law.
"""
from ss4.contracts import require, decode, encode, digest, MAX_RESULT
from ss8.viewer import frame, QUANTITIES
from .history import read
from .fields import enrich, compatible, QUANTITIES as THERMAL_QUANTITIES


def _study(ws, rid, sample=None):
    saved = read(ws, rid)
    if saved['schema']=='structural_sim_thermal_assembly_readback_v1':
        require(sample is None,'Use read_thermal_assembly_inspection with case_index, not a source sample','unsupported')
        from .assembly_inspection import frames as assembly_frames
        return saved,assembly_frames(ws,saved)
    model_bytes = ws.read(saved['model_path'])
    model = decode(model_bytes)
    frames = []
    total = 0
    for snapshot, entry in zip(saved['snapshots'], saved['receipt']['samples']):
        if sample is not None and snapshot['sample'] != sample:
            continue
        require(snapshot.get('schema') == 'structural_sim_thermal_snapshot_v1' and
                snapshot.get('physical_time_advance') is False, 'Unsupported saved snapshot', 'corrupt_result')
        require(digest(model_bytes) == snapshot['model_sha256'],
                'Frozen model changed during inspection', 'corrupt_result')
        raw = ws.read('thermal_runs/' + rid + '/' + entry['thermal_path'])
        require(digest(raw) == snapshot['thermal_sha256'],
                'Frozen temperatures changed during inspection', 'corrupt_result')
        temperatures = decode(raw)['members']
        require(len(temperatures) == len(saved['mapping']), 'Incomplete cell inspection', 'corrupt_result')
        cells = []
        for row, temperature in zip(saved['mapping'], temperatures):
            require(row['member'] == temperature['member'], 'Cell/member mismatch', 'corrupt_result')
            cells.append(dict(row, **{k: temperature[k] for k in
                              ('temperature_k', 'stress_free_temperature_k', 'expansion_per_k')}))
        time = dict(sample=snapshot['sample'], time_num=snapshot['time_num'], time_den=snapshot['time_den'])
        # Floating seconds are display scheduling only; exact time travels alongside them.
        state = dict(time_s=time['time_num'] / time['time_den'], **time)
        f = frame(model, snapshot['result'],
                  f"sample {time['sample']} | {time['time_num']}/{time['time_den']} s", state)
        f.update(thermal_sample=time, cells=cells)
        enrich(f)
        total += len(encode(f))
        require(total <= MAX_RESULT, 'Thermal presentation exceeds32MiB', 'capacity')
        frames.append(f)
    return saved, frames


def inspect(ws, rid, sample):
    require(type(sample) is int and 0 <= sample <= 1000, 'Stored sample must be an integer from0 to1000')
    saved, frames = _study(ws, rid, sample)
    selected = next((f for f in frames if f['thermal_sample']['sample'] == sample), None)
    require(selected is not None, 'Sample is not retained in this study', 'not_found')
    out = dict(schema='structural_sim_thermal_inspection_v1', request_id=rid,
               receipt_sha256=digest(encode(saved['receipt'])), source=saved['receipt']['source'],
               frame=selected, physical_time_advance=False, interpretation='independent quasi-static equilibrium')
    require(len(encode(out)) <= MAX_RESULT, 'Inspection exceeds32MiB', 'capacity')
    return out


def bundle(ws, rid, comparison=None):
    saved, frames = _study(ws, rid)
    quantities = [dict(key=k, label=l, units=u, signed=s) for k, l, u, s in THERMAL_QUANTITIES + QUANTITIES]
    ranges = {}
    for q in quantities:
        available = [p['fields'][q['key']] for f in frames for p in f['points'] if q['key'] in p['fields']]
        ranges[q['key']] = dict(low=min(available) if available else None,
                               high=max(available) if available else None, count=len(available))
    assembly=saved['schema']=='structural_sim_thermal_assembly_readback_v1'
    source=saved['receipt'].get('source') if not assembly else dict(binding_sources=saved['receipt']['source_provenance'],mapping_sha256=saved['receipt']['files']['map.json'])
    out = dict(schema='structural_sim_spatial_view_v1', inspection_kind='thermal_quasistatic',
               frames=frames, quantities=quantities, ranges=ranges,
               provenance=dict(request_id=rid, receipt_sha256=digest(encode(saved['receipt'])),
                               source=source, native=saved['receipt']['native']),
               source=None, physical_time_advance=False,
               interpolation='discrete retained thermal samples; no temporal interpolation',
               visibility='orthographic X-ray wireframe', whole_ss8_qualified=False)
    if assembly:out['time_identity']='assembly_case'
    if comparison is not None:
        other = bundle(ws, comparison)
        compatible(out, other)
        out['comparison'] = other
        for q in quantities:
            a, b = out['ranges'][q['key']], other['ranges'][q['key']]
            v = [x for x in (a['low'], a['high'], b['low'], b['high']) if x is not None]
            out['ranges'][q['key']] = dict(low=min(v) if v else None, high=max(v) if v else None, count=a['count']+b['count'])
    require(len(encode(out)) <= MAX_RESULT, 'Thermal presentation exceeds32MiB', 'capacity')
    out['content_sha256'] = digest(encode(out))
    require(len(encode(out)) <= MAX_RESULT, 'Final thermal presentation exceeds32MiB', 'capacity')
    return out
