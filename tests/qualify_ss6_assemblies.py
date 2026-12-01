"""SS6.5 connected planar assembly qualification; no mixed shell claims."""
import argparse
import copy
import math
import numpy as np
from membrane_opensees_reference import solve as external_membrane
from plate_opensees_reference import solve as external_plate
from plate_qualification_models import orthotropic
from qualify_ss6_orthotropic import vectors
from ss6_qualification_models import chain, rotate
from ss6_qualification_support import Qualification, reference_identity


def closed_form(q, model, result):
    profile = model['profile']
    height = model['nodes'][3]['y_m']
    elastic = model['attachments'][0]['kind'] == 'elastic'
    if profile == 'membrane_2d':
        force = 1000
        tip = 0
        energy = 0
        for panel, material in zip(model['panels'], model['materials']):
            modulus = material.get('orthotropic', {}).get('ex_pa', material['youngs_modulus_pa'])
            compliance = 1 / (modulus * panel['thickness_m'] * height)
            tip += force * compliance
            energy += .5 * force ** 2 * compliance
        if elastic:
            for joint in model['attachments']:
                stiffness = joint['stiffness'][0] * (height if joint.get('per_length') else 1)
                tip += force / stiffness
                energy += .5 * force ** 2 / stiffness
        end = [n for n, xy in zip(result['nodes'], result['mesh']['nodes'])
               if abs(xy['x_m'] - 3) < 1e-10]
        for node in end:
            q.close(node['ux_m'], tip)
            q.close(node['uy_m'], 0)
        for cell in result['cells']:
            index = int(cell['id'].split(':')[0].replace('panel', ''))
            expected_stress = force / (model['panels'][index]['thickness_m'] * height)
            for point in cell['points']:
                vectors(q, point['stress_sx_sy_txy_pa'], [expected_stress, 0, 0], .01)
        for joint, authored in zip(result['attachments'], model['attachments']):
            q.check(joint['force_assessed'] == elastic, 'Exact forces remain unassessed')
            if elastic:
                k = authored['stiffness'][0] * (height if authored.get('per_length') else 1)
                q.close(joint['force_on_a_fx_fy_mz'][0], force, 1e-7)
                q.close(joint['relative_displacement_ux_uy_rz'][0], force / k)
        q.close(sum(r['fx_n'] for r in result['reactions']), -force, 1e-7)
    else:
        # Constant cylindrical bending, unit couple per width; nu_xy=0.
        tip = 0
        rotation = 0
        energy = 0
        for i, (panel, material) in enumerate(zip(model['panels'], model['materials'])):
            modulus = material.get('orthotropic', {}).get('ex_pa', material['youngs_modulus_pa'])
            rigidity = modulus * panel['thickness_m'] ** 3 / 12
            tip += (2.5 - i) / rigidity
            rotation += 1 / rigidity
            energy += height / (2 * rigidity)
        if elastic:
            for i, authored in enumerate(model['attachments'], 1):
                k = authored['stiffness'][2] * (height if authored.get('per_length') else 1)
                tip += (3 - i) * height / k
                rotation += height / k
                energy += height ** 2 / (2 * k)
        end = [n for n, xy in zip(result['nodes'], result['mesh']['nodes'])
               if abs(xy['x_m'] - 3) < 1e-10]
        for node in end:
            q.close(node['w_m'], tip)
            q.close(node['ry_rad'], -rotation)
        for cell in result['cells']:
            index = int(cell['id'].split(':')[0].replace('panel', ''))
            thickness = model['panels'][index]['thickness_m']
            for point in cell['points']:
                vectors(q, point['moment_nm_per_m'], [1, 0, 0], 1e-6)
                vectors(q, point['top_stress_pa'], [-6 / thickness ** 2, 0, 0], .01)
        for joint, authored in zip(result['attachments'], model['attachments']):
            q.check(joint['force_assessed'] == elastic, 'Exact forces remain unassessed')
            if elastic:
                k = authored['stiffness'][2] * (height if authored.get('per_length') else 1)
                q.close(joint['force_on_a_fz_mx_my'][2], -height, 1e-6)
                q.close(joint['relative_displacement_w_rx_ry'][2], -height / k)
        q.close(sum(r['my_origin_nm'] for r in result['reactions']), height, 1e-6)
    q.close(result['strain_energy_j'], energy, 1e-12)
    return dict(tip_m=tip, strain_energy_j=energy)


def external(q, model, result):
    membrane = model['profile'] == 'membrane_2d'
    reference = external_membrane(model) if membrane else external_plate(model)
    keys = ['ux_m', 'uy_m'] if membrane else ['w_m', 'rx_rad', 'ry_rad']
    q.check([n['id'] for n in result['nodes']] == [n['id'] for n in reference['nodes']],
            'Stable node identity against independent mesh author')
    worst = vectors(q, [[n[k] for k in keys] for n in result['nodes']], reference['u'])
    reaction_keys = ['fx_n', 'fy_n', 'moment_origin_nm'] if membrane else ['fz_n', 'mx_origin_nm', 'my_origin_nm']
    vectors(q, [sum(n[k] for n in result['reactions']) for k in reaction_keys],
            reference['reactions'], 1e-7 if membrane else 1e-6)
    q.close(result['strain_energy_j'], reference['energy'], 1e-12)
    if membrane:
        for cell, (stress, strain) in zip(result['cells'], reference['fields']):
            vectors(q, [p['stress_sx_sy_txy_pa'] for p in cell['points']], stress, .01)
            vectors(q, [p['strain_ex_ey_gamma_xy'] for p in cell['points']], strain, 1e-12)
        q.close(result['attachment_energy_j'], reference['spring_energy'], 1e-12)
        vectors(q, [sum(j['force_on_a_fx_fy_mz'][i] for j in result['attachments']) for i in range(2)],
                reference['attachment_force'], 1e-7)
    else:
        # OpenSees stress response order mapped by existing adapter; moments opposite sign.
        for cell, fields in zip(result['cells'], reference['fields']):
            vectors(q, [p['moment_nm_per_m'] for p in cell['points']], -fields[:, 3:6], 1e-6)
    return worst


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    refs = reference_identity()
    with Qualification(args.binary, args.output, 'SS6.5') as q:
        for profile in ['membrane_2d', 'plate_2d']:
            for varied in [False, True]:
                for elastic in [False, True]:
                    model = chain(profile, elastic=elastic, varied=varied)
                    result = q.solve(model, f'{profile}_{varied}_{elastic}')
                    metrics = closed_form(q, model, result)
                    worst = external(q, model, result)
                    q.rows.append(dict(case='three_panel_serial', profile=profile, varied=varied,
                                       elastic=elastic, external_budget_ratio=worst, **metrics))
                    # Wider interface: total K = distributed stiffness times actual length.
                    if elastic and varied:
                        per_length = chain(profile, height=2, elastic=True, varied=True)
                        for joint in per_length['attachments']:
                            joint['per_length'] = True
                        total = copy.deepcopy(per_length)
                        for joint in total['attachments']:
                            joint['per_length'] = False
                            joint['stiffness'] = [2 * v for v in joint['stiffness']]
                        a = q.solve(per_length, profile + '_per_length')
                        b = q.solve(total, profile + '_equivalent_total')
                        closed_form(q, per_length, a)
                        external(q, per_length, a)
                        keys = ['ux_m', 'uy_m'] if profile == 'membrane_2d' else ['w_m', 'rx_rad', 'ry_rad']
                        vectors(q, [[n[k] for k in keys] for n in a['nodes']],
                                [[n[k] for k in keys] for n in b['nodes']])
                        q.close(a['attachment_energy_j'], b['attachment_energy_j'], 1e-12)
                        q.rows.append(dict(case='total_per_length_equivalence', profile=profile, interface_length_m=2))
            # Generic orthotropic piecewise exact solution, separate from OpenSees isotropic law.
            model = chain(profile, varied=True, elastic=True)
            for material in model['materials']:
                e = material['youngs_modulus_pa']
                material['orthotropic'] = dict(ex_pa=e, ey_pa=e / 3, gxy_pa=e / 10,
                    nu_xy=0, allowable_y_tension_pa=8e6, allowable_y_compression_pa=6e6,
                    gxz_pa=e / 12, gyz_pa=e / 20)
            base = q.solve(model, profile + '_orthotropic_chain')
            metrics = closed_form(q, model, base)
            angle = .37
            rotated = q.solve(rotate(model, angle), profile + '_rotated_orthotropic_chain')
            keys = ['ux_m', 'uy_m'] if profile == 'membrane_2d' else ['rx_rad', 'ry_rad']
            rot = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
            vectors(q, [[n[k] for k in keys] for n in rotated['nodes']],
                    np.array([[n[k] for k in keys] for n in base['nodes']]) @ rot.T)
            if profile == 'plate_2d':
                vectors(q, [n['w_m'] for n in rotated['nodes']], [n['w_m'] for n in base['nodes']])
            q.close(rotated['strain_energy_j'], base['strain_energy_j'], 1e-12)
            q.rows.append(dict(case='orthotropic_three_panel_covariance', profile=profile, angle=angle, **metrics))
            # Mesh change preserves finite interface resultants and integrated stiffness.
            refined = copy.deepcopy(model)
            for panel in refined['panels']:
                panel.update(divisions_x=8, divisions_y=8)
            fine = q.solve(refined, profile + '_refined_orthotropic_chain')
            closed_form(q, refined, fine)
            q.close(fine['attachment_energy_j'], base['attachment_energy_j'], 1e-12)
            q.rows.append(dict(case='orthotropic_interface_refinement', profile=profile, mesh_per_panel=[8, 8]))
            # Combined real load paths through heterogeneous panels: body + edge/patch loading.
            realistic = chain(profile, elastic=True, varied=True, nx=6, ny=4)
            if profile == 'membrane_2d':
                realistic['gravity_m_s2'] = [1, -2, 0]
                realistic['loads'][0]['components'][1] = 200
            else:
                realistic['gravity_m_s2'] = [0, 0, -2]
                realistic['loads'] = [dict(id='patch', target='panel2', kind='pressure',
                    components=[0] * 6, pressure_pa=-20, patch=[.15, .2, .75, .8])]
            result = q.solve(realistic, profile + '_combined_loads')
            worst = external(q, realistic, result)
            q.rows.append(dict(case='heterogeneous_body_and_patch_or_edge', profile=profile,
                               external_budget_ratio=worst, mesh_per_panel=[6, 4]))
            for name in ['missing_interface', 'nonmatching', 'offset']:
                bad = copy.deepcopy(realistic)
                if name == 'missing_interface':
                    bad['attachments'].pop()
                    statuses = ['underconstrained']
                elif name == 'nonmatching':
                    bad['panels'][-1]['divisions_y'] += 1
                    statuses = ['unsupported', 'invalid_model']
                else:
                    for node in bad['nodes'][-4:]:
                        node['x_m'] += .02
                    statuses = ['unsupported', 'invalid_model']
                q.refuse(bad, profile + '_' + name, statuses)
        q.publish(refs)


if __name__ == '__main__':
    main()
