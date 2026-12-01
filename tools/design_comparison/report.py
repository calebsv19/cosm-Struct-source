"""Geometry-linked tradeoffs; no ranking, capacity synthesis or heat solver."""
import math
from ss4.contracts import digest, encode


def metrics(v, model, mechanical, thermal):
    nodes = {n['id']: n['xyz_m'] for n in model['nodes']}
    sections = {s['id']: s for s in model['sections']}
    members = {m['id']: m for m in model['members']}
    parts = []
    for p in v['assembly']['parts']:
        points = [nodes[n] for n in p['node_ids']]
        parts.append(dict(id=p['id'], role=p['role'], node_ids=p['node_ids'], member_ids=p['member_ids'],
                          centerline_extent_xyz_m=[max(x[i] for x in points)-min(x[i] for x in points) for i in range(3)] if points else None,
                          members=[dict(id=k, length_m=math.dist(nodes[members[k]['node_a']], nodes[members[k]['node_b']]),
                                        section=sections[members[k]['section']]) for k in p['member_ids']]))
    def response(r):
        return dict(maximum_nodal_translation_m=max(math.hypot(*n['displacement'][:3]) for n in r['nodes']),
                    maximum_member_chord_deflection_bound_m=max(m['chord_deflection_bound_m'] for m in r['members']),
                    governing_interface_demands=r['governing'], equilibrium=r['equilibrium'],
                    interfaces=[dict(id=i['id'], demand=i['demand'], force_on_a_local=i['force_on_a_local']) for i in r['interfaces']])
    s = v['space_envelope']
    return dict(id=v['id'], assembly_sha256=digest(encode(v['assembly'])), model_sha256=digest(encode(model)),
                reference=v['assembly']['reference'], geometry_links=v['geometry_links'], part_dimensions=parts,
                modeled_mass_kg=mechanical['total_modeled_mass_kg'], space_envelope=s,
                intrusion_m=s['inward_sign']*(s['inner_face_x_m']-s['wall_x_m']), remaining_width_m=s['inward_sign']*(s['opposite_wall_x_m']-s['inner_face_x_m']),
                mechanical=response(mechanical), thermal=None if thermal is None else response(thermal))


def comparison(d, rows, native, source_hashes):
    baseline = rows[0]; changes = []
    for r in rows[1:]:
        changes.append(dict(baseline=baseline['id'], candidate=r['id'],
                            mass_delta_kg=r['modeled_mass_kg']-baseline['modeled_mass_kg'],
                            remaining_width_delta_m=r['remaining_width_m']-baseline['remaining_width_m'],
                            mechanical_translation_delta_m=r['mechanical']['maximum_nodal_translation_m']-baseline['mechanical']['maximum_nodal_translation_m']))
    return dict(schema='structural_sim_design_comparison_result_v1', id=d['id'], native=native, source_hashes=source_hashes,
                variants=rows, changes=changes, structural_adequacy='unassessed',
                scope='Independent linear static variants; changes are design tradeoffs, not error or convergence estimates',
                geometry_scope='Exact reference bytes and authored part links; centerline extents and authored outer-face envelopes are not mesh registration or collision proof',
                thermal_scope='Explicit one-way member T/Tref/alpha and authored constant material properties; interface side temperatures and fastener coverage are retained evidence, not conductance or isolation calculations')


def markdown(r):
    lines = ['# Design comparison: '+r['id'], '', r['scope'], '', r['geometry_scope'], '', r['thermal_scope'], '',
             '**Overall structural adequacy: unassessed.**', '',
             '| Variant | Mass kg | Remaining width m | Mechanical max nodal motion m | With thermal m |',
             '|---|---:|---:|---:|---:|']
    for v in r['variants']:
        lines.append('| %s | %.9g | %.9g | %.9g | %s |' % (v['id'], v['modeled_mass_kg'], v['remaining_width_m'],
                     v['mechanical']['maximum_nodal_translation_m'], 'not supplied' if v['thermal'] is None else '%.9g'%v['thermal']['maximum_nodal_translation_m']))
    lines += ['', 'result.json retains part/member dimensions, linked node IDs, source hashes, signed mass/space/motion deltas and governing demands. Per-variant native files retain every nodal/member/connection result.', '',
              'Reference binding establishes reproducibility against saved bytes, not currentness of an external file, accuracy of authored registration, or physical capacity. Thermal assumptions and incomplete fastener paths remain explicit in the saved source. No automatic best-design ranking.']
    return '\n'.join(lines)+'\n'
