"""Closed assembly metadata; numerical spatial admission remains native-owned."""
import math
from ss4.contracts import closed, decode, encode, identifier, require

SCHEMA = 'structural_sim_mounting_assembly_v1'
QUANTITIES = ('tension_n', 'compression_n', 'shear_n', 'moment_nm')


def number(v, positive=False):
    require(type(v) in (int, float) and math.isfinite(v) and
            (not positive or v > 0), 'Expected finite number', 'invalid_model')


def vector(v, count=3):
    require(isinstance(v, list) and len(v) == count, 'Invalid vector', 'invalid_model')
    for x in v:
        number(x)


def text(v):
    require(isinstance(v, str) and 0 < len(v) <= 2048, 'Missing descriptive evidence', 'invalid_model')


def basis(v):
    closed(v, ('status', 'source'))
    require(v['status'] in ('assumed', 'supplied', 'derived'), 'Invalid input basis', 'invalid_model')
    text(v['source'])


def records(rows, maximum):
    require(isinstance(rows, list) and len(rows) <= maximum, 'Record bound exceeded', 'capacity')
    out = {}
    for row in rows:
        require(isinstance(row, dict), 'Invalid record', 'invalid_model')
        key = identifier(row.get('id'))
        require(key not in out, 'Duplicate stable ID: ' + key, 'invalid_model')
        out[key] = row
    return out


def validate(d):
    closed(d, ('schema', 'id', 'coordinate_system', 'reference', 'load_case',
               'parts', 'interfaces', 'payloads', 'model'), ('compliant_interfaces', 'contact_history', 'cabinet_model'))
    require(d['schema'] == SCHEMA, 'Unsupported assembly schema', 'unsupported')
    identifier(d['id'])
    require(d['coordinate_system'] == 'right_handed_z_up_meters', 'Assembly requires SI Z-up coordinates', 'unsupported')
    closed(d['reference'], ('id', 'revision', 'frame', 'geometry_basis'))
    for value in d['reference'].values():
        text(value)
    closed(d['load_case'], ('id', 'description', 'basis'))
    identifier(d['load_case']['id']); text(d['load_case']['description']); basis(d['load_case']['basis'])
    m = d['model']
    require(isinstance(m, dict) and m.get('schema') == 'structural_sim_spatial_model_v1'
            and m.get('profile') == 'frame_3d', 'First mounting block admits spatial frames only', 'unsupported')
    require(m.get('coordinate_system') == d['coordinate_system'] and m.get('length_unit') == 'm',
            'Model/assembly coordinate mismatch', 'invalid_model')
    vector(m.get('gravity_m_s2'))
    require(not m.get('panels') and not m.get('payloads'), 'Panel and inertia admission deferred', 'unsupported')
    nodes = records(m.get('nodes'), 81)
    members = records(m.get('members'), 128)
    joints = records(m.get('connections'), 64)
    records(m.get('loads'), 128)
    require(nodes and members and joints, 'Assembly needs nodes, members and connections', 'invalid_model')
    parts = records(d['parts'], 128)
    owned = []
    node_owners = []
    for p in parts.values():
        closed(p, ('id', 'role', 'member_ids', 'node_ids', 'basis', 'source_refs'))
        require(p['role'] in ('body_support', 'furring', 'cabinet', 'bracket', 'fastener', 'payload', 'interface_layer'),
                'Unknown part role', 'unsupported')
        basis(p['basis'])
        for field, table in (('member_ids', members), ('node_ids', nodes)):
            require(isinstance(p[field], list) and all(isinstance(x, str) for x in p[field]) and len(p[field]) == len(set(p[field]))
                    and all(x in table for x in p[field]), 'Unknown/duplicate part entity', 'invalid_model')
        require(isinstance(p['source_refs'], list) and len(p['source_refs']) <= 32, 'Invalid source references', 'invalid_model')
        for ref in p['source_refs']:
            text(ref)
        owned.extend(p['member_ids'])
        node_owners.extend(p['node_ids'])
    require(len(owned) == len(set(owned)) and set(owned) == set(members),
            'Each member must belong to exactly one part', 'invalid_model')
    require(len(node_owners) == len(set(node_owners)) and set(node_owners) == set(nodes),
            'Each node must belong to exactly one part', 'invalid_model')
    interfaces = records(d['interfaces'], 64)
    covered = []
    for v in interfaces.values():
        closed(v, ('id', 'connection_id', 'stack', 'behavior', 'stiffness_basis',
                   'installation_ref', 'installation_conditions', 'capacity_checks'))
        require(v['connection_id'] in joints, 'Unknown connection', 'invalid_model')
        j = joints[v['connection_id']]; covered.append(j['id'])
        require(type(j.get('kind')) is int and j['kind'] in (0, 1), 'Unsupported connection kind', 'unsupported')
        require(v['behavior'] == ('exact_tie' if j['kind'] == 0 else 'linear_elastic') or
                (j['kind'] == 1 and v['behavior'] == 'linear_layer_group'),
                'Behavior does not match native connection', 'unsupported')
        require(isinstance(v['stack'], list) and all(isinstance(x, str) for x in v['stack']) and 2 <= len(v['stack']) <= 12
                and len(v['stack']) == len(set(v['stack'])) and all(x in parts for x in v['stack']),
                'Invalid connection stack', 'invalid_model')
        stack_nodes = {n for part in v['stack'] for n in parts[part]['node_ids']}
        require(j.get('node_a') in stack_nodes and j.get('node_b') in stack_nodes,
                'Connection endpoints are outside the declared stack', 'invalid_model')
        basis(v['stiffness_basis']); text(v['installation_ref']); text(v['installation_conditions'])
        checks = records(v['capacity_checks'], 16)
        for c in checks.values():
            closed(c, ('id', 'quantity', 'allowable', 'basis', 'source', 'installation_ref'))
            require(c['quantity'] in QUANTITIES and c['basis'] == 'supplied_allowable',
                    'Only supplied installation-specific allowables are admitted', 'unsupported')
            number(c['allowable'], True); text(c['source'])
            require(c['installation_ref'] == v['installation_ref'], 'Capacity installation mismatch', 'invalid_model')
    require(len(covered) == len(set(covered)) and set(covered) == set(joints),
            'Every native connection needs exactly one interface', 'invalid_model')
    from .layers import validate_groups
    validate_groups(d, parts, joints, interfaces)
    contact_count = sum(g['layer']['normal_behavior'] == 'compression_only' for g in d.get('compliant_interfaces', []))
    if contact_count:
        require('contact_history' in d, 'Compression-only cases require an explicit contact history', 'invalid_model')
        h=d['contact_history']; closed(h, ('steps', 'maximum_iterations'))
        require(type(h['maximum_iterations']) is int and 1 <= h['maximum_iterations'] <= 128, 'Contact iteration bound invalid', 'invalid_model')
        steps=records(h['steps'], 128);require(steps, 'Contact history must not be empty', 'invalid_model')
        for s in steps.values():
            closed(s, ('id', 'load_factor', 'preload_factor'));number(s['load_factor']);number(s['preload_factor'])
            require(abs(s['load_factor']) <= 1e6 and 0 <= s['preload_factor'] <= 1, 'Invalid contact load/preload factor', 'invalid_model')
    else:
        require('contact_history' not in d, 'Contact history requires compression-only interfaces', 'unsupported')
    payloads = records(d['payloads'], 32)
    for p in payloads.values():
        closed(p, ('id', 'part_id', 'node', 'mass_kg', 'com_offset_m', 'basis'))
        require(p['part_id'] in parts and p['node'] in nodes, 'Unknown payload part/node', 'invalid_model')
        require(p['node'] in parts[p['part_id']]['node_ids'], 'Payload node outside owning part', 'invalid_model')
        number(p['mass_kg'], True); vector(p['com_offset_m']); basis(p['basis'])
    from .cabinet import validate_cabinet
    validate_cabinet(d, parts, members, joints, interfaces)
    return d


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def compile_model(d):
    validate(d)
    m = decode(encode(d['model']))
    for p in d['payloads']:
        lid = 'payload_' + p['id']
        identifier(lid)
        require(all(x['id'] != lid for x in m['loads']), 'Reserved payload load ID collision', 'invalid_model')
        force = [p['mass_kg'] * a for a in m['gravity_m_s2']]
        moment = cross(p['com_offset_m'], force)
        vector(force); vector(moment)
        m['loads'].append(dict(id=lid, target=p['node'], kind=0, local=0,
                               values=force + moment))
    require(len(m['loads']) <= 128, 'Compiled payload load bound exceeded', 'capacity')
    from .layers import expand
    expand(d, m)
    return m
