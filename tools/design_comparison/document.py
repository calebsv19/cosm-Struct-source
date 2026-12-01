"""Bounded design descriptions and explicit, one-way thermal boundary inputs."""
from mounting.document import basis, compile_model, number, records, text
from ss4.contracts import HASH, closed, identifier, require


def binding(v):
    closed(v, ('path', 'sha256'))
    text(v['path'])
    require(isinstance(v['sha256'], str) and HASH.fullmatch(v['sha256']), 'Invalid source digest', 'invalid_model')


def validate(d):
    closed(d, ('schema', 'id', 'geometry', 'variants'))
    require(d['schema'] == 'structural_sim_design_comparison_v1', 'Unknown design comparison schema', 'unsupported')
    identifier(d['id']); binding(d['geometry'])
    variants = records(d['variants'], 8)
    require(2 <= len(variants) <= 8, 'Comparison requires two to eight variants', 'capacity')
    baseline = d['variants'][0]['assembly']
    for v in variants.values():
        closed(v, ('id', 'assembly', 'space_envelope', 'geometry_links'), ('thermal_source',))
        a = v['assembly']; m = compile_model(a)
        require('contact_history' not in a, 'Design comparison currently admits independent linear static cases', 'unsupported')
        require(a['reference'] == baseline['reference'], 'Variants must use the same reference revision and frame', 'incompatible_cases')
        # Density/section/geometry may change; the intended external load is fixed.
        require(a['load_case'] == baseline['load_case'] and a['payloads'] == baseline['payloads'] and
                a['model']['gravity_m_s2'] == baseline['model']['gravity_m_s2'] and
                a['model']['loads'] == baseline['model']['loads'],
                'Variants must preserve authored payload, acceleration and external loads', 'incompatible_cases')
        nodes = {n['id']: n['xyz_m'] for n in m['nodes']}
        s = v['space_envelope']
        closed(s, ('wall_x_m', 'opposite_wall_x_m', 'inner_face_x_m', 'inward_sign', 'node_ids', 'basis'))
        basis(s['basis'])
        for k in ('wall_x_m', 'opposite_wall_x_m', 'inner_face_x_m'): number(s[k])
        require(type(s['inward_sign']) is int and s['inward_sign'] in (-1, 1), 'Explicit X inward sign must be -1 or +1', 'invalid_model')
        sign = s['inward_sign']
        require(sign*s['wall_x_m'] <= sign*s['inner_face_x_m'] < sign*s['opposite_wall_x_m'], 'Invalid oriented X space envelope', 'invalid_model')
        require(isinstance(s['node_ids'], list) and s['node_ids'] and len(s['node_ids']) == len(set(s['node_ids'])) and
                all(n in nodes for n in s['node_ids']), 'Space envelope requires unique model node links', 'invalid_model')
        require(all(sign*s['wall_x_m'] <= sign*nodes[n][0] <= sign*s['inner_face_x_m'] for n in s['node_ids']),
                'Authored envelope does not contain linked centerlines', 'invalid_model')
        parts = {p['id'] for p in a['parts']}; seen = set()
        require(isinstance(v['geometry_links'], list) and len(v['geometry_links']) == len(parts), 'Every part needs a geometry link', 'invalid_model')
        for link in v['geometry_links']:
            closed(link, ('part_id', 'source_entity', 'basis'))
            require(link['part_id'] in parts and link['part_id'] not in seen, 'Unknown/duplicate linked part', 'invalid_model')
            seen.add(link['part_id']); text(link['source_entity']); basis(link['basis'])
        if 'thermal_source' in v: binding(v['thermal_source'])
    return d


def thermal_input(t, assembly):
    closed(t, ('schema', 'reference', 'members', 'interfaces'))
    require(t['schema'] == 'structural_sim_thermal_interface_inputs_v1', 'Unknown thermal input schema', 'unsupported')
    require(t['reference'] == assembly['reference'], 'Thermal source reference revision/frame mismatch', 'identity_mismatch')
    members = {m['id']: m for m in assembly['model']['members']}
    require(isinstance(t['members'], list) and len(t['members']) == len(members), 'Every member needs explicit thermal input, including unchanged members', 'invalid_model')
    seen = set(); rows = []
    for r in t['members']:
        closed(r, ('member', 'material_id', 'temperature_k', 'stress_free_temperature_k', 'expansion_per_k', 'basis', 'property_basis'))
        key = r['member']
        require(key in members and key not in seen, 'Unknown/duplicate thermal member', 'invalid_model'); seen.add(key)
        require(r['material_id'] == members[key]['material'], 'Thermal material assignment mismatch', 'identity_mismatch')
        basis(r['basis']); basis(r['property_basis'])
        for k in ('temperature_k', 'stress_free_temperature_k'): number(r[k], positive=True)
        number(r['expansion_per_k'])
        rows.append({k: r[k] for k in ('member', 'temperature_k', 'stress_free_temperature_k', 'expansion_per_k')})
    ids = {i['id'] for i in assembly['interfaces']}; seen = set()
    require(isinstance(t['interfaces'], list) and len(t['interfaces']) == len(ids), 'Every mechanical interface needs explicit thermal coverage', 'invalid_model')
    for r in t['interfaces']:
        closed(r, ('interface_id', 'side_a_temperature_k', 'side_b_temperature_k', 'fastener_paths', 'basis'))
        require(r['interface_id'] in ids and r['interface_id'] not in seen, 'Unknown/duplicate thermal interface', 'invalid_model'); seen.add(r['interface_id'])
        for k in ('side_a_temperature_k', 'side_b_temperature_k'): number(r[k], positive=True)
        require(r['fastener_paths'] in ('included_in_source', 'omitted', 'unknown'), 'Invalid thermal bridge coverage', 'invalid_model')
        basis(r['basis'])
    return dict(schema='structural_sim_prescribed_member_temperature_v1', members=rows)
