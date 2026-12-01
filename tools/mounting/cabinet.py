"""Cabinet product/joint evidence adapter. All equilibrium stays native-owned."""
import math
from ss4.contracts import closed, require
from .document import basis, number, records, text

KINDS = ('bearing_cleat', 'screw', 'bonded', 'grooved', 'integrated')


def validate_cabinet(d, parts, members, joints, interfaces):
    if 'cabinet_model' not in d:
        return
    c = d['cabinet_model']
    closed(c, ('boards', 'joints', 'response_nodes', 'response_displacement_limit_m', 'description'))
    number(c['response_displacement_limit_m'], True)
    text(c['description'])
    require('contact_history' not in d, 'Cabinet joint profile currently requires linear static paths', 'unsupported')
    boards = records(c['boards'], 32)
    require(boards, 'Cabinet model needs board evidence', 'invalid_model')
    sections = {s['id']: s for s in d['model']['sections']}
    materials = {s['id']: s for s in d['model']['materials']}
    covered = []
    for b in boards.values():
        closed(b, ('id', 'part_id', 'member_ids', 'product', 'grain_or_product_axis',
                   'width_m', 'thickness_m', 'stiffness_basis', 'composite_action'))
        require(b['part_id'] in parts, 'Unknown board part', 'invalid_model')
        text(b['product']); basis(b['stiffness_basis'])
        require(b['grain_or_product_axis'] in ('along_member', 'across_member', 'effective_product_axis'),
                'Declare the grain/product axis relative to each member', 'unsupported')
        require(b['composite_action'] == 'none', 'Stacked composite stiffness needs a verified shear-transfer model', 'unsupported')
        for f in ('width_m', 'thickness_m'):
            number(b[f], True)
        ids = b['member_ids']
        require(isinstance(ids, list) and ids and len(set(ids)) == len(ids) and
                all(x in parts[b['part_id']]['member_ids'] for x in ids), 'Board members outside part', 'invalid_model')
        w, t = b['width_m'], b['thickness_m']
        for mid in ids:
            m = members[mid]; s = sections[m['section']]
            # The authored member local y is the board width; local z thickness.
            for f, expected in [('area_m2', w*t), ('iy_m4', w*t**3/12),
                                ('iz_m4', t*w**3/12), ('extreme_y_m', w/2), ('extreme_z_m', t/2)]:
                require(math.isclose(s[f], expected, rel_tol=1e-9, abs_tol=1e-24),
                        'Board thickness/width inconsistent with native section: '+mid, 'invalid_model')
            require('orthotropic' not in materials[m['material']],
                    'This profile uses effective directional beam moduli, not a panel orthotropic law', 'unsupported')
        covered.extend(ids)
    require(len(covered) == len(set(covered)) and set(covered) == set(members),
            'Every cabinet member needs one board/product description', 'invalid_model')
    groups = records(c['joints'], 32)
    require(groups, 'Cabinet model needs joint descriptions', 'invalid_model')
    used = []
    for g in groups.values():
        closed(g, ('id', 'interface_ids', 'engagement_m', 'edge_distance_m', 'substrate_thickness_m',
                   'geometry_basis', 'bond_evidence', 'paths'))
        for f in ('engagement_m', 'edge_distance_m', 'substrate_thickness_m'):
            number(g[f], True)
        basis(g['geometry_basis']); basis(g['bond_evidence'])
        require(isinstance(g['interface_ids'], list) and g['interface_ids'] and
                len(set(g['interface_ids'])) == len(g['interface_ids']) and
                all(x in interfaces for x in g['interface_ids']), 'Unknown/duplicate cabinet interface', 'invalid_model')
        paths = records(g['paths'], 8)
        require(set(paths) == set(g['interface_ids']), 'Exactly one path description per interface required', 'invalid_model')
        reference = joints[interfaces[g['interface_ids'][0]]['connection_id']]
        for iid in g['interface_ids']:
            p = paths[iid]; closed(p, ('id', 'kind', 'fastener_count', 'evidence'))
            require(p['kind'] in KINDS, 'Unknown cabinet joint type', 'unsupported'); basis(p['evidence'])
            require(type(p['fastener_count']) is int and 0 <= p['fastener_count'] <= 128,
                    'Invalid fastener count', 'invalid_model')
            require((p['kind'] == 'screw') == (p['fastener_count'] > 0),
                    'Only screw paths declare positive fastener counts', 'invalid_model')
            v = interfaces[iid]; j = joints[v['connection_id']]
            require(v['behavior'] == 'linear_elastic' and j['kind'] == 1,
                    'Cabinet paths need finite assessed native springs', 'unsupported')
            require(all(j[f] == reference[f] for f in ('node_a', 'node_b', 'axis_x', 'local_y_hint', 'offset_a_m', 'offset_b_m')),
                    'Parallel joint paths must have identical endpoints, offsets and bases', 'invalid_model')
            # Normal +x is opening. An unbonded cleat receives no tangential or moment credit.
            if p['kind'] == 'bearing_cleat':
                require(j['dof_mask'] == 1 and all(x == 0 for x in j['stiffness'][1:]),
                        'Bearing cleat profile admits only normal support', 'unsupported')
            used.append(iid)
    require(len(used) == len(set(used)) and set(used) == set(interfaces),
            'Each cabinet interface needs exactly one joint path', 'invalid_model')
    nodes = {n['id'] for n in d['model']['nodes']}
    require(isinstance(c['response_nodes'], list) and c['response_nodes'] and
            len(c['response_nodes']) == len(set(c['response_nodes'])) and
            all(x in nodes for x in c['response_nodes']), 'Invalid cabinet response nodes', 'invalid_model')


def recover_cabinet(d, result):
    """Report solved path sharing, with no summed resistance or per-screw inference."""
    c = d['cabinet_model']; by_id = {v['id']: v for v in result['interfaces']}
    model_joints = {j['id']: j for j in d['model']['connections']}
    groups = []
    for g in c['joints']:
        rows = [by_id[i] for i in g['interface_ids']]
        # Native publishes only selected path coordinates. Merge the union,
        # comparing overlaps rather than interpreting unselected zeros as motion.
        delta = [0.]*6
        mask = 0
        for v in rows:
            selected = model_joints[v['connection_id']]['dof_mask']
            for i in range(6):
                if selected & (1 << i):
                    require(not mask & (1 << i) or abs(v['relative_displacement'][i]-delta[i]) <= 1e-12,
                            'Cabinet parallel path motion mismatch', 'invalid_result')
                    delta[i] = v['relative_displacement'][i]
            mask |= selected
        total = [sum(v['force_on_a_local'][i] for v in rows) for i in range(6)]
        paths = []
        for v, p in [(by_id[p['id']], p) for p in g['paths']]:
            f = v['force_on_a_local']; j = model_joints[v['connection_id']]
            energy = .5 * sum(a*b for a,b in zip(f, delta))
            require(energy >= -1e-10, 'Negative cabinet path energy', 'invalid_result')
            paths.append(dict(interface_id=v['id'], kind=p['kind'], force_on_a_local=f,
                              stiffness=j['stiffness'], component_force_fraction=[None if abs(t) < 1e-10 else x/t for x,t in zip(f,total)],
                              strain_energy_j=max(0,energy), evidence=p['evidence'], fastener_count=p['fastener_count'],
                              individual_fastener_demand='unassessed',
                              bearing_domain='uplift_outside_linear_bearing_approximation' if p['kind']=='bearing_cleat' and f[0] > 1e-7 else
                              ('compression_domain' if p['kind']=='bearing_cleat' else 'not_applicable')))
        groups.append(dict(id=g['id'], force_on_a_local=total, relative_displacement=delta, assessed_dof_mask=mask,
                           engagement_m=g['engagement_m'], edge_distance_m=g['edge_distance_m'],
                           substrate_thickness_m=g['substrate_thickness_m'], geometry_basis=g['geometry_basis'],
                           bond_evidence=g['bond_evidence'], paths=paths,
                           combined_capacity='unassessed_no_capacity_summation'))
    nodes = {n['id']: n for n in result['nodes']}
    response = [nodes[i] for i in c['response_nodes']]
    maximum = max(math.hypot(*n['displacement'][:3]) for n in response)
    return dict(boards=c['boards'], joints=groups,
                maximum_response_translation_m=maximum, response_displacement_limit_m=c['response_displacement_limit_m'],
                response_displacement_screen='exceeds_authored_limit' if maximum > c['response_displacement_limit_m'] else 'within_authored_limit',
                response_nodes=response,
                approximation_status='outside_bearing_domain' if any(p['bearing_domain'].startswith('uplift_') for g in groups for p in g['paths']) else 'within_declared_linear_profile',
                panel_scope='Effective single-board Euler-Bernoulli strips and frame racking; no plate action, transverse load spreading, orthotropic panel stress, stacked composite action or diaphragm credit',
                joint_scope='Authored finite linear paths; solved stiffness sharing only. No screw withdrawal/splitting, glue failure, groove breakout, creep or capacity interaction model. Edge and engagement evidence are recorded, not converted into resistance.')


def markdown_cabinet(c):
    lines = ['', '## Shelf and cabinet joints', '', '**Approximation status: '+c['approximation_status']+'. Overall adequacy remains unassessed.**', '', c['panel_scope'], '', c['joint_scope'], '',
             '| Joint | Path | Type | Normal N | Tangential N | Moment N m | Bearing domain |',
             '|---|---|---|---:|---:|---:|---|']
    for g in c['joints']:
        for p in g['paths']:
            f=p['force_on_a_local']
            lines.append('| %s | %s | %s | %.6g | %.6g | %.6g | %s |' %
                         (g['id'],p['interface_id'],p['kind'],f[0],math.hypot(*f[1:3]),math.hypot(*f[3:]),p['bearing_domain']))
        lines.append('')
        lines.append('Joint %s: engagement %.6g m; edge distance %.6g m; substrate %.6g m. Bond evidence (%s): %s.' %
                     (g['id'],g['engagement_m'],g['edge_distance_m'],g['substrate_thickness_m'],g['bond_evidence']['status'],g['bond_evidence']['source']))
    lines += ['', 'Maximum selected-node translation: %.6g m; authored limit %.6g m; %s. This is total motion, including support settlement.' % (c['maximum_response_translation_m'],c['response_displacement_limit_m'],c['response_displacement_screen']), '', '## Board/product assumptions', '']
    for b in c['boards']:
        lines.append('- %s: %s; width %.6g m, thickness %.6g m; grain/product axis %s; stiffness %s: %s. Composite action: none.' %
                     (b['id'],b['product'],b['width_m'],b['thickness_m'],b['grain_or_product_axis'],b['stiffness_basis']['status'],b['stiffness_basis']['source']))
    return '\n'.join(lines)+'\n'
