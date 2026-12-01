"""Sealed assembly readback and deterministic regeneration without executables."""
from ss4.contracts import require, closed, identifier, encode, decode, digest, MAX_RESULT, HASH
from .assembly_contract import specification
from .assembly_topology import derive
from .assembly_time import join
from .assembly_cases import cases, TEMPERATURE_FIELDS
from .thermal_source import THERMAL_LIMIT


def response(receipt, files, snapshots):
    result = dict(schema='structural_sim_thermal_assembly_readback_v1', status='completed', receipt=receipt,
        model_path='thermal_runs/'+receipt['request_id']+'/model.json', mapping=decode(files['map.json']),
        member_classification=decode(files['classification.json']), times=decode(files['times.json']),
        snapshots=snapshots, physical_time_advance=False)
    require(len(encode(result)) <= MAX_RESULT, 'Assembly readback response bound', 'capacity')
    return result

def read(ws, rid):
    identifier(rid); base = 'thermal_runs/'+rid; raw = ws.read(base+'/receipt.json'); receipt = decode(raw)
    closed(receipt, ('schema','request_id','status','native','host_sha256','source_provenance','cases','files','physical_time_advance','neutral_codec'))
    require(receipt['schema'] == 'structural_sim_thermal_assembly_history_v1' and receipt['request_id'] == rid and
            receipt['status'] == 'completed' and receipt['physical_time_advance'] is False and
            ws.read(base+'/READY') == (digest(raw)+'\n').encode(), 'Unsealed assembly', 'corrupt_result')
    require(isinstance(receipt['files'], dict) and len(receipt['files']) <= 142, 'Assembly file bound', 'corrupt_result')
    # Derive allowed paths before touching receipt-controlled filenames.
    request = ws.read(base+'/request.json'); spec = specification(decode(request))
    require(spec['request_id'] == rid, 'Saved request identity mismatch', 'corrupt_result')
    expected = {'request.json','template.json','model.json','map.json','classification.json','times.json'}
    expected.update('source-'+s['id']+'.json' for s in spec['sources'])
    require(isinstance(receipt['cases'], list) and len(receipt['cases']) == len(spec['times']), 'Saved case count mismatch', 'corrupt_result')
    for i, entry in enumerate(receipt['cases']):
        closed(entry, ('case_index','time_num','time_den','sources','thermal_path','result_path'))
        require(type(entry['case_index']) is int and entry['case_index'] == i and entry['thermal_path'] == f'case-{i}-thermal.json' and entry['result_path'] == f'case-{i}.json', 'Invalid case paths/index', 'corrupt_result')
        expected.update((entry['thermal_path'], entry['result_path']))
    require(set(receipt['files']) == expected, 'Unexpected or missing assembly file', 'corrupt_result')
    files = {}; total = 0
    for name, value in receipt['files'].items():
        require(isinstance(value, str) and HASH.fullmatch(value), 'Invalid artifact hash', 'corrupt_result')
        data = ws.read(base+'/'+name, MAX_RESULT); total += len(data)
        require(total <= 128*1024*1024 and digest(data) == value, 'Frozen assembly artifact changed', 'corrupt_result'); files[name] = data
    require(files['request.json'] == request and digest(files['template.json']) == spec['model_sha256'], 'Saved template/request binding differs', 'corrupt_result')
    traces = {}; provenance = receipt['source_provenance']
    require(isinstance(provenance, list) and len(provenance) == len(spec['sources']), 'Saved source count mismatch', 'corrupt_result')
    for source, binding in zip(spec['sources'], provenance):
        data = files['source-'+source['id']+'.json']; trace = decode(data, THERMAL_LIMIT)['payload']['trace']; spatial = trace['spatial']
        require(digest(data) == source['result_sha256'] and binding['id'] == source['id'] and binding['result_sha256'] == source['result_sha256'] and
                binding['engine'] == source['engine'] == trace['engine'] and binding['scenario_digest_fnv1a64'] == source['scenario_digest_fnv1a64'] == trace['scenario_digest_fnv1a64'] and
                binding['assembly_id'] == source['assembly_id'] == spatial['assembly_id'] and spatial['axis'] == source['axis'] and
                spatial['coordinate_unit'] == 'm' and spatial['temperature_unit'] == 'K' and encode(spatial['cells']) == encode(source['cells']), 'Saved source binding differs', 'corrupt_result')
        traces[source['id']] = trace
    model, mapping, classification = derive(decode(files['template.json']), traces, spec); times = join(spec, traces)
    for value, name in [(model,'model.json'),(mapping,'map.json'),(classification,'classification.json'),(times,'times.json')]:
        require(encode(value) == files[name], 'Saved assembly regeneration differs', 'corrupt_result')
    selected = cases(spec, traces, mapping, model, times); snapshots = []
    for case, entry in zip(selected, receipt['cases']):
        time = {k:case[k] for k in ('case_index','time_num','time_den','sources')}
        require(encode(time) == encode({k:entry[k] for k in time}), 'Saved exact time/source indices differ', 'corrupt_result')
        thermal = files[entry['thermal_path']]; record = decode(files[entry['result_path']], MAX_RESULT)
        closed(record, ('schema','case_index','time_num','time_den','sources','result','model_sha256','thermal_sha256','mechanical_only_members','mechanical_load_factor','physical_time_advance'))
        require(record['schema'] == 'structural_sim_thermal_assembly_snapshot_v1' and record['physical_time_advance'] is False and
                encode(time) == encode({k:record[k] for k in time}) and encode(case['thermal']) == thermal and
                record['model_sha256'] == digest(files['model.json']) and record['thermal_sha256'] == digest(thermal) and
                record['mechanical_load_factor'] == spec['load_factor'] and record['mechanical_only_members'] == case['mechanical_only_members'], 'Saved snapshot binding differs', 'corrupt_result')
        result = record['result']; require(result.get('schema') == 'structural_sim_spatial_static_v1' and result.get('status') == 'ok', 'Invalid accepted static result', 'corrupt_result')
        require(len(result['members']) == len(model['members']) and {m['id'] for m in result['members']} == {m['id'] for m in model['members']}, 'Saved result member identity differs', 'corrupt_result')
        for member in result['members']:
            neutral = member['id'] in case['mechanical_only_members']
            require(member.get('thermal_input_kind') == ('mechanical_only_zero_eigenstrain' if neutral else 'mapped_observation'), 'Saved thermal kind differs', 'corrupt_result')
            if neutral: require(not any(k in member for k in TEMPERATURE_FIELDS) and member['thermal_strain'] == 0, 'Mechanical-only result claims a temperature', 'corrupt_result')
        snapshots.append(record)
    return response(receipt, files, snapshots)
