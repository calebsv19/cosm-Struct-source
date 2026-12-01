"""Same-load/geometry stiffness sensitivity; no cross-model accuracy claim."""
from copy import deepcopy
import math
from ss4.contracts import require


def compare(a, b, da, db):
    require('contact_history' not in da and 'contact_history' not in db,
            'Contact histories require a separately authored history comparison; linear sensitivity is not applicable', 'unsupported')
    def fixed(d):
        d=deepcopy(d)
        for j in d['model']['connections']:
            j.pop('stiffness',None)
        for j in d['interfaces']:
            j.pop('stiffness_basis',None)
        for g in d.get('compliant_interfaces', []):
            for field in ('normal_modulus_pa', 'shear_moduli_pa', 'basis'):
                g['layer'].pop(field, None)
            for p in g['bypasses']:
                p.pop('stiffness_n_per_m', None); p.pop('basis', None)
        return d
    require(fixed(da) == fixed(db), 'Sensitivity requires identical geometry, loads, capacities and parts; only stiffness/basis may change', 'incompatible_cases')
    require(a['identity']['native'] == b['identity']['native'], 'Sensitivity requires identical native identity', 'incompatible_cases')
    def largest(r):
        return max(math.hypot(*n['displacement'][:3]) for n in r['nodes'])
    aa={v['id']:v for v in a['interfaces']};bb={v['id']:v for v in b['interfaces']}
    changes=[]
    for key,x in aa.items():
        y=bb[key]
        if x['demand'] is None:
            continue
        changes.append(dict(interface=key,force_change_n=math.dist(x['force_on_a_local'][:3],y['force_on_a_local'][:3]),
                            moment_change_nm=math.dist(x['force_on_a_local'][3:],y['force_on_a_local'][3:]),
                            baseline_demand=x['demand'],candidate_demand=y['demand']))
        if 'compliance' in x:
            other = {p['connection_id']: p for p in y['compliance']['paths']}
            changes[-1]['path_changes'] = [dict(connection_id=p['connection_id'],
                baseline_force_on_a_local=p['force_on_a_local'], candidate_force_on_a_local=other[p['connection_id']]['force_on_a_local'],
                baseline_component_force_fraction=p['component_force_fraction'],
                candidate_component_force_fraction=other[p['connection_id']]['component_force_fraction'],
                baseline_strain_energy_j=p['strain_energy_j'],candidate_strain_energy_j=other[p['connection_id']]['strain_energy_j'])
                for p in x['compliance']['paths']]
    from .document import compile_model
    original={j['id']:j['stiffness'] for j in compile_model(da)['connections']}
    changed=[dict(connection=j['id'],baseline=original[j['id']],candidate=j['stiffness'])
             for j in compile_model(db)['connections'] if original[j['id']] != j['stiffness']]
    return dict(schema='structural_sim_mounting_sensitivity_v1',scope='Same geometry/load, authored elastic stiffness sensitivity; not convergence or physical calibration',
                baseline_assembly_sha256=a['identity']['assembly_sha256'],candidate_assembly_sha256=b['identity']['assembly_sha256'],
                changed_connections=changed,baseline_maximum_nodal_translation_m=largest(a),
                candidate_maximum_nodal_translation_m=largest(b),interface_changes=changes,
                structural_adequacy='unassessed')
