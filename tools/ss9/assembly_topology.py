"""Deterministic connected-frame preparation with explicit source/member identity."""
import math
from ss4.contracts import require, encode, decode, digest
from .mapping import number

def generated(kind, source, member, ordinal):
    return 'ts4_'+kind+'_'+digest(encode([source, member]))[:24]+'_'+str(ordinal)

def derive(model, traces, spec):
    require(model.get('schema') == 'structural_sim_spatial_model_v1' and model.get('profile') == 'frame_3d' and
            model.get('coordinate_system') == 'right_handed_z_up_meters' and model.get('length_unit') == 'm' and not model.get('panels'),
            'Only spatial frame assemblies admitted', 'unsupported')
    require(not model.get('connections') and not model.get('attachments') and not model.get('regions') and not model.get('region_supports'),
            'CP4 entry admits rigid shared-node joints only', 'unsupported')
    members = model['members']; assignments = {x['member']: x for x in spec['members']}
    require({m['id'] for m in members} == set(assignments) and len(members) == len(assignments), 'Classify every authored member exactly once')
    nodes = {n['id']: n for n in model['nodes']}; used = {m[k] for m in members for k in ('node_a', 'node_b')}
    require(used == set(nodes), 'Unused authored nodes are not admitted')
    require(all(not m.get('release_a', 0) and not m.get('release_b', 0) for m in members), 'Released ends require separate thermal qualification', 'unsupported')
    require(all(load['kind'] == 0 and load['target'] in nodes for load in model.get('loads', [])), 'Only authored endpoint nodal loads admitted', 'unsupported')
    # Connectivity is by stable endpoint identity, not coordinate proximity.
    reached = {members[0]['node_a']}
    while True:
        old = set(reached)
        for m in members:
            if m['node_a'] in reached or m['node_b'] in reached: reached.update((m['node_a'], m['node_b']))
        if old == reached: break
    require(reached == used, 'Assembly must be connected by shared node IDs')
    result = decode(encode(model)); result['members'] = []; mapping = []; classes = []
    node_ids = set(nodes); member_ids = {m['id'] for m in members}
    materials = {m['id']: m for m in model['materials']}; sections = {s['id']: s for s in model['sections']}
    for member in members:
        rule = assignments[member['id']]
        if rule['mode'] == 'mechanical_only':
            result['members'].append(decode(encode(member))); classes.append(dict(member=member['id'], mode='mechanical_only', derived_members=[member['id']], thermal_fields_available=False)); continue
        source_id = rule['source']; trace = traces[source_id]; cells = trace['spatial']['cells']
        layers = {x['layer_id']: x for x in rule['layers']}
        require(set(layers) == {x['id'] for x in trace['scenario']['layers']}, 'Complete mechanical layer assignment required')
        a = nodes[member['node_a']]['xyz_m']; b = nodes[member['node_b']]['xyz_m']; delta = [y-x for x,y in zip(a,b)]
        length = math.hypot(*delta); end = number(cells[-1]['end_m'])
        require(math.isfinite(length) and abs(length-end) <= 1e-12+1e-10*length, 'Thermal length differs from member span')
        previous = member['node_a']; names = []
        ordered = list(enumerate(cells))
        if rule['direction'] == 'reverse': ordered.reverse()
        old_end = 0
        for ordinal, (source_index, cell) in enumerate(ordered):
            start, finish = ((cell['begin_m'], cell['end_m']) if rule['direction'] == 'forward' else (end-cell['end_m'], end-cell['begin_m']))
            require(abs(start-old_end) <= 1e-12+1e-10*end and finish > start, 'Contiguous mapped interval required'); old_end = finish
            layer = layers[cell['layer_id']]
            require(layer['material'] in materials and layer['section'] in sections, 'Unknown mechanical assignment')
            area = number(sections[layer['section']]['area_m2']); thermal_area = number(trace['scenario']['area_m2'])
            require(area > 0 and abs(area-thermal_area) <= 1e-14+1e-10*area, 'Thermal/structural area mismatch')
            mid = generated('m', source_id, member['id'], ordinal); require(mid not in member_ids, 'Generated member ID collision'); member_ids.add(mid)
            node = member['node_b'] if ordinal == len(cells)-1 else generated('n', source_id, member['id'], ordinal+1)
            if ordinal < len(cells)-1:
                require(node not in node_ids, 'Generated node ID collision'); node_ids.add(node)
                result['nodes'].append(dict(id=node, xyz_m=[x+d*(finish/end) for x,d in zip(a,delta)]))
            result['members'].append(dict(member, id=mid, node_a=previous, node_b=node, material=layer['material'], section=layer['section']))
            mapping.append(dict(cell_id=generated('c', source_id, member['id'], source_index), source_id=source_id,
                                source_cell_id=cell['cell_id'], source_cell_index=source_index, parent_member=member['id'],
                                member=mid, node_a=previous, node_b=node, direction=rule['direction'], layer_id=cell['layer_id'],
                                begin_m=start, end_m=finish, source_begin_m=cell['begin_m'], source_end_m=cell['end_m'],
                                material=layer['material'], section=layer['section'], stress_free_temperature_k=layer['stress_free_temperature_k'], expansion_per_k=layer['expansion_per_k']))
            names.append(mid); previous = node
        classes.append(dict(member=member['id'], mode='mapped', source_id=source_id, derived_members=names, thermal_fields_available=True))
    require(len(result['members']) <= 64 and len(result['nodes'])*6 <= 512, 'Combined derived member/full-coordinate capacity', 'capacity')
    return result, mapping, classes
