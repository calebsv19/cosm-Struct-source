"""CP4 closed assembly preparation contract; numerical execution is separate."""
from fractions import Fraction
from ss4.contracts import closed, require, identifier, HASH
from .mapping import number

SCHEMA = 'structural_sim_ts9_frame_assembly_history_v1'

def rational(row):
    closed(row, ('time_num', 'time_den'))
    n, d = row['time_num'], row['time_den']
    require(type(n) is int and type(d) is int and 0 <= n <= 2**53-1 and 1 <= d <= 2**53-1,
            'Nonnegative bounded exact rational time required')
    value = Fraction(n, d)
    require((value.numerator, value.denominator) == (n, d), 'Time must be reduced')
    return value

def specification(s):
    closed(s, ('schema', 'request_id', 'model_path', 'model_sha256', 'sources', 'members', 'times', 'load_factor'))
    require(s['schema'] == SCHEMA, 'Unsupported assembly mapping schema', 'unsupported')
    identifier(s['request_id'])
    require(isinstance(s['model_path'], str), 'Model path required')
    require(isinstance(s['model_sha256'], str) and HASH.fullmatch(s['model_sha256']), 'Model SHA256 required')
    require(abs(number(s['load_factor'])) <= 1e6, 'Load factor bound')
    require(isinstance(s['sources'], list) and 1 <= len(s['sources']) <= 8, 'Select1..8 sources', 'capacity')
    ids = set(); hashes = set()
    for source in s['sources']:
        closed(source, ('id', 'result_path', 'result_sha256', 'engine', 'scenario_digest_fnv1a64', 'assembly_id', 'axis', 'cells'))
        identifier(source['id']); require(source['id'] not in ids, 'Duplicate source ID'); ids.add(source['id'])
        require(isinstance(source['result_path'], str), 'Source path required')
        for key in ('result_sha256', 'engine'):
            require(isinstance(source[key], str) and HASH.fullmatch(source[key]), 'Source SHA256 required')
        require(source['result_sha256'] not in hashes, 'Duplicate source aliases; explicitly reuse one source ID')
        hashes.add(source['result_sha256'])
        h = source['scenario_digest_fnv1a64']
        require(isinstance(h, str) and len(h) == 16 and all(c in '0123456789abcdef' for c in h), 'Scenario digest required')
        identifier(source['assembly_id'])
        require(source['axis'] == 'along_member', 'Only along_member sources admitted', 'unsupported')
        require(isinstance(source['cells'], list) and 1 <= len(source['cells']) <= 64, 'Source cell bound', 'capacity')
    require(isinstance(s['members'], list) and 1 <= len(s['members']) <= 8, 'Select1..8 authored members', 'capacity')
    seen = set(); used = set()
    for row in s['members']:
        require(isinstance(row, dict), 'Member classification required')
        if row.get('mode') == 'mechanical_only':
            closed(row, ('member', 'mode'))
        else:
            closed(row, ('member', 'mode', 'source', 'direction', 'layers'))
            identifier(row['source'])
            require(row['mode'] == 'mapped' and row['source'] in ids, 'Unknown mapping mode/source')
            used.add(row['source'])
            require(row['direction'] in ('forward', 'reverse'), 'Explicit forward/reverse direction required')
            require(isinstance(row['layers'], list) and 1 <= len(row['layers']) <= 4, 'Layer assignment bound', 'capacity')
            layer_ids = set()
            for layer in row['layers']:
                closed(layer, ('layer_id', 'material', 'section', 'stress_free_temperature_k', 'expansion_per_k'))
                for key in ('layer_id', 'material', 'section'): identifier(layer[key])
                require(layer['layer_id'] not in layer_ids, 'Duplicate mechanical layer'); layer_ids.add(layer['layer_id'])
                require(number(layer['stress_free_temperature_k']) >= 0, 'Explicit nonnegative Tref required')
                number(layer['expansion_per_k'])
        identifier(row['member']); require(row['member'] not in seen, 'Duplicate member classification'); seen.add(row['member'])
    require(used == ids, 'Every source must be explicitly used')
    require(isinstance(s['times'], list) and 1 <= len(s['times']) <= 64, 'Select1..64 global times', 'capacity')
    times = [rational(t) for t in s['times']]
    require(times == sorted(set(times)), 'Global times must be unique and increasing')
    return s
