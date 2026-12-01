"""Linear lumped layers and parallel paths; native springs own the mechanics."""
from copy import deepcopy
import math
from ss4.contracts import closed, identifier, require


def path_ids(group):
    return ['layer_' + group['id']] + ['bypass_' + group['id'] + '_' + p['id'] for p in group['bypasses']]


def stiffnesses(group):
    layer = group['layer']
    ratio = layer['area_m2'] / layer['thickness_m']
    return [[ratio * v for v in [layer['normal_modulus_pa'], *layer['shear_moduli_pa']]]] + [
        list(p['stiffness_n_per_m']) for p in group['bypasses']]


def validate_groups(d, parts, joints, interfaces):
    from .document import basis, number, records, vector
    groups = records(d.get('compliant_interfaces', []), 16)
    targets = []
    generated = set()
    for group in groups.values():
        closed(group, ('id', 'interface_id', 'layer', 'bypasses'))
        require(isinstance(group['interface_id'], str) and group['interface_id'] in interfaces,
                'Unknown compliant interface', 'invalid_model')
        v = interfaces[group['interface_id']]; targets.append(v['id'])
        j = joints[v['connection_id']]
        require(v['behavior'] == 'linear_layer_group' and j['kind'] == 1 and
                j.get('dof_mask') == 7 and j.get('stiffness') == [0]*6 and j.get('force_limits', [0]*6) == [0]*6,
                'Layer group requires a zero-stiffness translation-only placeholder without native limits', 'invalid_model')
        require(not v['capacity_checks'], 'Aggregate layer/bypass capacity checks are not supported', 'unsupported')
        layer = group['layer']
        closed(layer, ('part_id', 'normal_behavior', 'area_m2', 'thickness_m', 'normal_modulus_pa',
                       'shear_moduli_pa', 'maximum_abs_strain', 'basis'), ('initial_gap_m', 'friction_coefficient'))
        contact = layer['normal_behavior'] == 'compression_only'
        require(contact or layer['normal_behavior'] == 'bilateral_linear', 'Unknown normal layer behavior', 'unsupported')
        if contact:
            number(layer.get('initial_gap_m', 0)); number(layer.get('friction_coefficient', 0))
            require(layer.get('initial_gap_m', 0) >= 0 and layer.get('friction_coefficient', 0) >= 0,
                    'Gap and friction must be nonnegative', 'invalid_model')
        else:
            require('initial_gap_m' not in layer and 'friction_coefficient' not in layer,
                    'Contact fields require compression_only', 'unsupported')
        require(isinstance(layer['part_id'], str) and layer['part_id'] in v['stack'] and
                parts[layer['part_id']]['role'] == 'interface_layer', 'Layer part must be in its interface stack', 'invalid_model')
        require(not parts[layer['part_id']]['member_ids'] and not parts[layer['part_id']]['node_ids'],
                'Lumped layer parts must be metadata-only; geometry and mass are not inferred', 'unsupported')
        for f in ('area_m2', 'thickness_m', 'normal_modulus_pa', 'maximum_abs_strain'):
            number(layer[f], True)
        require(layer['maximum_abs_strain'] <= 1, 'Invalid authored linear strain range', 'invalid_model')
        vector(layer['shear_moduli_pa'], 2)
        for x in layer['shear_moduli_pa']:
            number(x, True)
        if contact:
            require(abs(layer['shear_moduli_pa'][0]-layer['shear_moduli_pa'][1]) <= 1e-12*max(layer['shear_moduli_pa']),
                    'Contact friction requires isotropic tangential stiffness', 'unsupported')
        basis(layer['basis'])
        bypasses = records(group['bypasses'], 4)
        for p in bypasses.values():
            closed(p, ('id', 'part_id', 'stiffness_n_per_m', 'basis'), ('normal_rest_shift_m', 'normal_behavior'))
            vector(p['stiffness_n_per_m'])
            if 'normal_behavior' in p:
                require(contact and p['normal_behavior'] in ('bilateral_linear','tension_only'),
                        'Bypass normal behavior requires a compression-only contact group', 'unsupported')
                require(p['normal_behavior'] != 'tension_only' or p['stiffness_n_per_m'][0]>0,
                        'Tension-only bypass requires positive normal stiffness', 'invalid_model')
                require(p['normal_behavior'] != 'tension_only' or layer.get('initial_gap_m',0)==0,
                        'This profile requires zero initial gap for tension-only bolts; unseated slack mechanisms are deferred', 'unsupported')
            if 'normal_rest_shift_m' in p:
                number(p['normal_rest_shift_m'])
                require(contact and p['normal_rest_shift_m'] <= 0 and p['stiffness_n_per_m'][0] > 0,
                        'Preload shortening requires a compression-only group and normal bypass stiffness', 'unsupported')
            require(isinstance(p['part_id'], str) and p['part_id'] in v['stack'] and p['part_id'] != layer['part_id'],
                    'Bypass part must be a distinct part in the interface stack', 'invalid_model')
            vector(p['stiffness_n_per_m']); basis(p['basis'])
            require(all(x >= 0 for x in p['stiffness_n_per_m']) and any(x > 0 for x in p['stiffness_n_per_m']),
                    'Bypass stiffness must be passive with at least one selected axis', 'invalid_model')
        for pid in path_ids(group):
            identifier(pid)
            require(pid not in joints and pid not in generated, 'Generated path ID collision', 'invalid_model')
            generated.add(pid)
        for stiffness in stiffnesses(group):
            for k in stiffness:
                number(k)
                require(k >= 0, 'Invalid derived stiffness', 'invalid_model')
        require(all(k > 0 for k in stiffnesses(group)[0]), 'Derived layer stiffness underflow', 'invalid_model')
    require(len(targets) == len(set(targets)) and set(targets) ==
            {v['id'] for v in interfaces.values() if v['behavior'] == 'linear_layer_group'},
            'Each layered interface needs exactly one group', 'invalid_model')
    contacts = sum(g['layer']['normal_behavior'] == 'compression_only' for g in groups.values())
    require(len(joints) - len(groups) + len(generated) - contacts <= 64, 'Expanded path connection bound exceeded', 'capacity')
    return groups


def expand(d, model):
    """Replace each placeholder with explicit springs at the identical reference point."""
    groups = {g['interface_id']: g for g in d.get('compliant_interfaces', [])}
    by_connection = {v['connection_id']: groups[v['id']] for v in d['interfaces'] if v['id'] in groups}
    out = []
    for joint in model['connections']:
        group = by_connection.get(joint['id'])
        if group is None:
            out.append(joint)
            continue
        for index, (pid, stiffness) in enumerate(zip(path_ids(group), stiffnesses(group))):
            if index == 0 and group['layer']['normal_behavior'] == 'compression_only':
                continue
            p = deepcopy(joint); p['id'] = pid
            p['stiffness'] = stiffness + [0, 0, 0]
            p['dof_mask'] = sum(1 << i for i, k in enumerate(stiffness) if k > 0)
            out.append(p)
    model['connections'] = out


def recover(group, raw_joints):
    """Aggregate only work-conjugate, co-located native path outputs."""
    ids = path_ids(group)
    native = [raw_joints[k] for k in ids]
    require(all(j['force_assessed'] for j in native), 'Layer path force is not assessed', 'invalid_result')
    delta = native[0]['relative_displacement']
    require(all(math.dist(j['relative_displacement'], delta) <= 1e-12 * max(1, math.hypot(*delta)) for j in native),
            'Parallel paths have inconsistent relative motion', 'invalid_result')
    forces = [sum(j['force_on_a_local'][i] for j in native) for i in range(6)]
    paths = []
    descriptions = [dict(part_id=group['layer']['part_id'], basis=group['layer']['basis'])] + group['bypasses']
    for i, (pid, joint, k, description) in enumerate(zip(ids, native, stiffnesses(group), descriptions)):
        f = joint['force_on_a_local']
        energy = .5 * sum(a*b for a, b in zip(f, delta))
        require(energy >= -1e-12, 'Negative passive path energy', 'invalid_result')
        paths.append(dict(connection_id=pid, role='layer' if i == 0 else 'bypass',
                          part_id=description['part_id'], basis=description['basis'],
                          stiffness_n_per_m=k, force_on_a_local=f, relative_displacement=joint['relative_displacement'],
                          component_force_fraction=[None if abs(forces[n]) <= 1e-12 else f[n]/forces[n] for n in range(3)],
                          strain_energy_j=energy, capacity_coverage='unassessed'))
    layer = group['layer']; thickness = layer['thickness_m']
    normal = delta[0]/thickness
    shear = [delta[1]/thickness, delta[2]/thickness]
    measure = max(abs(normal), math.hypot(*shear))
    diagnostics = dict(normal_strain=normal, shear_strain=shear,
                       average_normal_stress_pa=native[0]['force_on_a_local'][0]/layer['area_m2'],
                       average_shear_stress_pa=[v/layer['area_m2'] for v in native[0]['force_on_a_local'][1:3]],
                       strain_measure='max(abs(normal), resultant shear)', measured_strain=measure,
                       maximum_abs_strain=layer['maximum_abs_strain'],
                       linear_strain_screen='within_authored_range' if measure <= layer['maximum_abs_strain'] else 'outside_authored_range',
                       normal_state='tension_requires_bond_or_precompression' if normal > 1e-12 else
                       ('compression' if normal < -1e-12 else 'zero'),
                       interpretation='Bilateral effective spring only; no contact opening, preload, friction, creep, damping or thermal isolation is modeled')
    return dict(force_assessed=True, relative_displacement=delta, force_on_a_local=forces), dict(
        group_id=group['id'], area_m2=layer['area_m2'], thickness_m=thickness,
        effective_stiffness_n_per_m=[sum(k[i] for k in stiffnesses(group)) for i in range(3)],
        paths=paths, diagnostics=diagnostics, strain_energy_j=sum(p['strain_energy_j'] for p in paths))
