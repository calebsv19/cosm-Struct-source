"""Demand and explicit evidence gaps, without a second numerical solver."""
import math
from ss4.contracts import require


def summarize(d, model, raw):
    require(raw.get('schema') == 'structural_sim_spatial_static_v1', 'Unexpected native result', 'invalid_result')
    joints = {v['id']: v for v in raw['connections']}
    interfaces = []
    from .layers import recover
    groups = {g['interface_id']: g for g in d.get('compliant_interfaces', [])}
    for v in d['interfaces']:
        layer_report = None
        if v['id'] in groups:
            j, layer_report = recover(groups[v['id']], joints)
        else:
            j = joints[v['connection_id']]
        demand = None
        if j['force_assessed']:
            f = j['force_on_a_local']
            demand = dict(tension_n=max(0, f[0]), compression_n=max(0, -f[0]),
                          shear_n=math.hypot(f[1], f[2]), moment_nm=math.hypot(*f[3:]))
        checks = [dict(id=c['id'], quantity=c['quantity'], allowable=c['allowable'],
                       source=c['source'], installation_ref=c['installation_ref'],
                       utilization=None if demand is None else demand[c['quantity']]/c['allowable'],
                       status='unassessed' if demand is None else
                       ('within_supplied_allowable' if demand[c['quantity']] <= c['allowable'] else 'exceeds_supplied_allowable'))
                  for c in v['capacity_checks']]
        interfaces.append(dict(id=v['id'], connection_id=v['connection_id'], stack=v['stack'],
                               behavior=v['behavior'], stiffness_basis=v['stiffness_basis'],
                               installation_ref=v['installation_ref'], installation_conditions=v['installation_conditions'],
                               force_on_a_local=j['force_on_a_local'] if demand is not None else None,
                               relative_displacement=j['relative_displacement'], demand=demand,
                               capacity_checks=checks, capacity_coverage='partial' if checks and demand is not None else 'unassessed'))
        if layer_report is not None:
            interfaces[-1]['compliance'] = layer_report
    nodes = {n['id']: n['xyz_m'] for n in model['nodes']}
    native_nodes = {n['id']: n for n in raw['nodes']}
    supports = [dict(id=s['id'], node=s['node'], dof_mask=s['dof_mask'],
                     aggregate_nodal_constraint_reaction=native_nodes[s['node']]['reaction'])
                for s in model['supports']]
    materials = {m['id']: m for m in model['materials']}
    sections = {s['id']: s for s in model['sections']}
    member_mass = {}
    for m in model['members']:
        length = math.dist(nodes[m['node_a']], nodes[m['node_b']])
        member_mass[m['id']] = materials[m['material']]['density_kg_m3'] * sections[m['section']]['area_m2'] * length
    masses = [dict(id=p['id'], role=p['role'], basis=p['basis'], source_refs=p['source_refs'],
                   modeled_member_mass_kg=sum(member_mass[x] for x in p['member_ids']),
                   authored_payload_mass_kg=sum(v['mass_kg'] for v in d['payloads'] if v['part_id'] == p['id']))
              for p in d['parts']]
    force_scale = max(1, sum(math.hypot(*n['applied'][:3]) for n in raw['nodes']))
    moment_scale = max(1, sum(math.hypot(*n['applied'][3:]) + math.hypot(*n['applied'][:3]) *
                              math.hypot(*nodes[n['id']]) for n in raw['nodes']))
    equilibrium = dict(force_balance_n=raw['force_balance_n'], moment_balance_nm=raw['moment_balance_nm'],
                       relative_residual=raw['relative_residual'],
                       force_relative=math.hypot(*raw['force_balance_n'])/force_scale,
                       moment_relative=math.hypot(*raw['moment_balance_nm'])/moment_scale)
    require(max(equilibrium['force_relative'], equilibrium['moment_relative'], raw['relative_residual']) <= 1e-8,
            'Assembly equilibrium check failed', 'invalid_result')
    governing = {}
    for quantity in ('tension_n', 'compression_n', 'shear_n', 'moment_nm'):
        assessed = [x for x in interfaces if x['demand'] is not None]
        governing[quantity] = None if not assessed else max(
            (dict(interface=x['id'], value=x['demand'][quantity]) for x in assessed), key=lambda x: x['value'])
    assumed = [dict(part=p['id'], source=p['basis']['source']) for p in d['parts'] if p['basis']['status'] == 'assumed']
    result = dict(schema='structural_sim_mounting_result_v1', assembly_id=d['id'], reference=d['reference'],
                load_case=d['load_case'], status='solved', structural_adequacy='unassessed',
                scope='Linear small-displacement frame and elastic interface demands; no contact, preload, slip, insert/body-sheet failure or physical certification',
                sign_convention='force_on_a_local: +local x is reported as tension, -x compression; author node A/B and local x to match the physical opening direction',
                capacity_scope='Checks cover only each supplied scalar allowable; no combined-load interaction or complete failure-mode coverage',
                mass_scope='Member density mass plus authored payloads; massless metadata parts are excluded, not inferred',
                parts=masses, total_modeled_mass_kg=sum(x['modeled_member_mass_kg']+x['authored_payload_mass_kg'] for x in masses),
                payloads=d['payloads'], effective_acceleration_m_s2=model['gravity_m_s2'],
                interfaces=interfaces, governing=governing, assumed_parts=assumed,
                equilibrium=equilibrium, strain_energy_j=raw['strain_energy_j'],
                supports=supports, reaction_scope=raw['reactions_scope'],
                nodes=raw['nodes'], members=raw['members'])
    if groups:
        energy = sum(v['compliance']['strain_energy_j'] for v in interfaces if 'compliance' in v)
        require(energy <= raw['strain_energy_j']*(1+1e-8)+1e-10,
                'Compliant path energy exceeds assembled energy', 'invalid_result')
        result['compliant_energy_j'] = energy
        result['compliant_linear_range'] = 'outside_authored_range' if any(
            v['compliance']['diagnostics']['linear_strain_screen'] == 'outside_authored_range'
            for v in interfaces if 'compliance' in v) else 'within_authored_range'
        result['compliant_scope'] = 'Massless co-located bilateral translational paths; effective moduli and their authored range are not physical calibration. Thickness changes stiffness only; model offsets define stand-off geometry.'
    if 'cabinet_model' in d:
        from .cabinet import recover_cabinet
        result['cabinet_model'] = recover_cabinet(d, result)
    return result


def markdown(r):
    lines = ['# Mounting assembly: ' + r['assembly_id'], '',
             'Solved linear demand case. **Overall structural adequacy: unassessed.**', '', r['scope'], '',
             'Modeled member and payload mass: %.6g kg.' % r['total_modeled_mass_kg'], '',
             '| Interface | Tension N | Compression N | Shear N | Moment N m | Capacity coverage |',
             '|---|---:|---:|---:|---:|---|']
    for x in r['interfaces']:
        f = x['demand']
        values = ['unassessed']*4 if f is None else ['%.6g' % f[q] for q in ('tension_n','compression_n','shear_n','moment_nm')]
        lines.append('| ' + ' | '.join([x['id']] + values + [x['capacity_coverage']]) + ' |')
    lines += ['', '## Connection assumptions and supplied checks', '']
    for x in r['interfaces']:
        lines += ['- %s: %s. Stiffness %s: %s. Installation %s: %s.' %
                  (x['id'], ' -> '.join(x['stack']), x['stiffness_basis']['status'],
                   x['stiffness_basis']['source'], x['installation_ref'], x['installation_conditions'])]
        for c in x['capacity_checks']:
            lines.append('  - %s: %s; utilization %s. Source: %s.' % (c['id'], c['status'], c['utilization'], c['source']))
        if 'compliance' in x:
            c = x['compliance']; diag = c['diagnostics']
            lines.append('  - Layer: area %.6g m2, thickness %.6g m; normal strain %.6g, shear strain %s; %s; %s.' %
                         (c['area_m2'], c['thickness_m'], diag['normal_strain'], diag['shear_strain'],
                          diag['linear_strain_screen'], diag['normal_state']))
            for path in c['paths']:
                lines.append('  - %s path %s: local force %s N; energy %.6g J; component shares %s; %s: %s.' %
                             (path['role'], path['connection_id'], path['force_on_a_local'][:3], path['strain_energy_j'],
                              path['component_force_fraction'], path['basis']['status'], path['basis']['source']))
            lines.append('  - ' + diag['interpretation'])
    lines += ['', '## Limits and evidence gaps', '', r['sign_convention'], '', r['capacity_scope'], '', r['mass_scope'], '',
              'Unknown capacities, exact-tie force partitions and unmodeled parts remain unassessed. Assumed stiffness is not measured body or fastener behavior.', '',
              'See result.json for governing demands, part/input provenance, joint motion, member stress/deflection fields and equilibrium; native_result.json retains the complete native solve.']
    report = '\n'.join(lines) + '\n'
    if 'cabinet_model' in r:
        from .cabinet import markdown_cabinet
        report += markdown_cabinet(r['cabinet_model'])
    return report
