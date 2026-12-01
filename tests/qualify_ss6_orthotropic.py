"""SS6.4 generic orthotropic planar qualification; references are optional."""
import argparse
import copy
import math
import json
import numpy as np
from membrane_qualification_models import combined, racking, tension
from membrane_skfem_reference import reference as membrane_reference
from plate_qualification_models import plate, orthotropic
from plate_ritz_reference import reference as ritz
from qualify_plate_continuum import navier
from ss6_qualification_models import rotate
from ss6_qualification_support import Qualification, reference_identity, ROOT


def vectors(q, actual, expected, floor=1e-10):
    actual, expected = np.asarray(actual), np.asarray(expected)
    q.check(actual.shape == expected.shape, 'Matched vector shape')
    budgets = floor + 1e-6 * np.abs(expected)
    q.check(np.all(np.isfinite(actual)) and np.all(np.abs(actual - expected) <= budgets),
            ('Matched vectors', float(np.max(np.abs(actual - expected) / budgets))))
    return float(np.max(np.abs(actual - expected) / budgets))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    refs = reference_identity()
    with Qualification(args.binary, args.output, 'SS6.4') as q:
        # Arbitrary constant stress has an exact orthotropic compliance solution.
        for ratio in [.01, 1, 100]:
            for angle in [-.73, 0, .31, math.pi / 2]:
                model = combined(angle, ratio)
                o = model['materials'][0]['orthotropic']
                ex, ey, g, nu = [o[k] for k in ['ex_pa', 'ey_pa', 'gxy_pa', 'nu_xy']]
                c, s = math.cos(angle), math.sin(angle)
                rotation = np.array([[c, -s], [s, c]])
                stress = np.array([[1e6, .3e6], [.3e6, -.5e6]])
                local = rotation.T @ stress @ rotation
                strain = np.array([[local[0, 0] / ex - nu * local[1, 1] / ex,
                                    local[0, 1] / (2 * g)],
                                   [local[0, 1] / (2 * g),
                                    local[1, 1] / ey - nu * local[0, 0] / ex]])
                global_strain = rotation @ strain @ rotation.T
                ref = membrane_reference('combined', 4, 2, angle=angle,
                                         orthotropic=(ex, ey, g, nu))
                result = q.solve(model, f'affine_{ratio}_{angle}')
                worst = 0
                for xy, node in zip(result['mesh']['nodes'], result['nodes']):
                    # Author's restraints fix ux/uy at origin and uy at (L,0),
                    # choosing ux=exx*x+gamma*y and uy=eyy*y.
                    expected = [global_strain[0, 0] * xy['x_m'] +
                                2 * global_strain[0, 1] * xy['y_m'],
                                global_strain[1, 1] * xy['y_m']]
                    vectors(q, ref['evaluate'](xy['x_m'], xy['y_m'])[0], expected)
                    worst = max(worst, vectors(q, [node['ux_m'], node['uy_m']], expected))
                for cell in result['cells']:
                    for point in cell['points']:
                        vectors(q, point['stress_sx_sy_txy_pa'], [1e6, -.5e6, .3e6], .01)
                        vectors(q, point['material_stress_pa'],
                                [local[0, 0], local[1, 1], local[0, 1]], .01)
                expected_energy = .02 * (stress[0, 0] * global_strain[0, 0] +
                    stress[1, 1] * global_strain[1, 1] + 2 * stress[0, 1] * global_strain[0, 1])
                q.close(result['strain_energy_j'], expected_energy, 1e-12)
                q.close(ref['energy'], expected_energy, 1e-12)
                q.rows.append(dict(case='affine_compliance', ratio=ratio, angle=angle,
                                   maximum_displacement_budget_ratio=worst))
        # Isotropic limit at nonzero material angle, including finite transverse shear.
        for profile, model in [('membrane', tension()),
                               ('plate_thin', plate(8, 8, thickness=.005)),
                               ('plate_thick', plate(8, 8, thickness=.1))]:
            base = q.solve(model, profile + '_isotropic')
            isotropic = copy.deepcopy(model)
            m = isotropic['materials'][0]
            e, nu = m['youngs_modulus_pa'], m['poisson_ratio']
            g = e / (2 * (1 + nu))
            m['orthotropic'] = dict(ex_pa=e, ey_pa=e, gxy_pa=g, nu_xy=nu,
                allowable_y_tension_pa=m['allowable_tension_pa'],
                allowable_y_compression_pa=m['allowable_compression_pa'])
            if model['profile'] == 'plate_2d':
                m['orthotropic'].update(gxz_pa=g, gyz_pa=g)
            isotropic['panels'][0]['material_angle_rad'] = .61
            result = q.solve(isotropic, profile + '_isotropic_limit')
            keys = ['ux_m', 'uy_m'] if model['profile'] == 'membrane_2d' else ['w_m', 'rx_rad', 'ry_rad']
            vectors(q, [[n[k] for k in keys] for n in result['nodes']],
                    [[n[k] for k in keys] for n in base['nodes']])
            q.close(result['strain_energy_j'], base['strain_energy_j'], 1e-12)
            q.rows.append(dict(case=profile + '_isotropic_limit'))
        # Model/material co-rotation: fixed-edge supports are geometric zero conditions.
        for profile in ['membrane', 'plate']:
            model = racking(8, 4) if profile == 'membrane' else plate(8, 8, support='clamped')
            law = orthotropic()
            model['materials'][0]['orthotropic'] = law
            model['panels'][0]['material_angle_rad'] = .31
            base = q.solve(model, profile + '_covariance_base')
            angle = .43
            result = q.solve(rotate(model, angle), profile + '_covariance_rotated')
            c, s = math.cos(angle), math.sin(angle)
            rot = np.array([[c, -s], [s, c]])
            keys = ['ux_m', 'uy_m'] if profile == 'membrane' else ['rx_rad', 'ry_rad']
            vectors(q, [[n[k] for k in keys] for n in result['nodes']],
                    np.array([[n[k] for k in keys] for n in base['nodes']]) @ rot.T)
            if profile == 'plate':
                vectors(q, [n['w_m'] for n in result['nodes']], [n['w_m'] for n in base['nodes']])
            key = 'stress_sx_sy_txy_pa' if profile == 'membrane' else 'top_stress_pa'
            for a, b in zip(result['cells'], base['cells']):
                for actual, original in zip(a['points'], b['points']):
                    x, y, shear = original[key]
                    expected = rot @ np.array([[x, shear], [shear, y]]) @ rot.T
                    vectors(q, actual[key], [expected[0, 0], expected[1, 1], expected[0, 1]], .01)
            q.close(result['strain_energy_j'], base['strain_energy_j'], 1e-12)
            q.rows.append(dict(case=profile + '_model_material_covariance', angle=angle))
        # Membrane orthotropic racking against independently converged Q2 fields.
        for angle in [0, .31, math.pi / 2]:
            law = orthotropic()
            params = tuple(law[k] for k in ['ex_pa', 'ey_pa', 'gxy_pa', 'nu_xy'])
            coarse = membrane_reference('racking', 32, 16, angle=angle, orthotropic=params)
            fine = membrane_reference('racking', 64, 32, angle=angle, orthotropic=params)
            probes = [(x, y) for x in np.linspace(.5, 1.5, 7) for y in np.linspace(.25, .75, 7)]
            field0 = np.array([coarse['evaluate'](*p)[1] for p in probes])
            field1 = np.array([fine['evaluate'](*p)[1] for p in probes])
            reference_global = max(abs(coarse['energy'] / fine['energy'] - 1),
                                   abs(coarse['topmean'] / fine['topmean'] - 1))
            reference_field = np.linalg.norm(field0 - field1) / np.linalg.norm(field1)
            q.check(reference_global <= .0025 and reference_field <= .005,
                    ('Q2 reference convergence', angle, reference_global, reference_field))
            errors = []
            for nx, ny in [(8, 4), (16, 8), (32, 16)]:
                model = racking(nx, ny)
                model['materials'][0]['orthotropic'] = law
                model['panels'][0]['material_angle_rad'] = angle
                result = q.solve(model, f'racking_{angle}_{nx}')
                top = sorted([(xy['x_m'], n['ux_m']) for xy, n in
                    zip(result['mesh']['nodes'], result['nodes']) if abs(xy['y_m'] - 1) < 1e-10])
                mean = sum((b[0] - a[0]) * (a[1] + b[1]) / 2 for a, b in zip(top, top[1:])) / 2
                error = abs(mean / fine['topmean'] - 1)
                energy_error = abs(result['strain_energy_j'] / fine['energy'] - 1)
                points = [p for cell in result['cells'] for p in cell['points']
                          if .5 <= p['x_m'] <= 1.5 and .25 <= p['y_m'] <= .75]
                expected = np.array([fine['evaluate'](p['x_m'], p['y_m'])[1] for p in points])
                field_error = np.linalg.norm(np.array([p['stress_sx_sy_txy_pa'] for p in points]) -
                                            expected) / np.linalg.norm(expected)
                errors.append(error)
                q.rows.append(dict(case='orthotropic_racking', angle=angle, mesh=[nx, ny],
                    movement_error=error, energy_error=energy_error, interior_field_error=float(field_error),
                    reference_global_convergence=reference_global, reference_field_convergence=float(reference_field)))
                print('Racking', angle, nx, error, field_error, flush=True)
            q.check(errors[-1] < errors[0] and errors[-1] <= .02 and
                    energy_error <= .02 and field_error <= .05, 'Racking refined frozen budgets')
        # Principal orthotropy (Navier) and rotated coupling/patches (independent Ritz).
        for angle in [0, math.pi / 2]:
            for thickness in [.005, .03, .1]:
                model = plate(32, 32, thickness=thickness, orthotropic=orthotropic(), angle=angle)
                result = q.solve(model, f'navier_{angle}_{thickness}')
                samples = [p for cell in result['cells'] for p in cell['points']
                           if .35 < p['x_m'] < .65 and .35 < p['y_m'] < .65]
                points = [[.5, .5]] + [[p['x_m'], p['y_m']] for p in samples]
                a, b = navier(model, 80, points), navier(model, 120, points)
                globalconv = max(abs(a['w'][0] / b['w'][0] - 1), abs(a['energy'] / b['energy'] - 1))
                center = result['nodes'][16 * 33 + 16]['w_m']
                sag = abs(center / b['w'][0] - 1)
                energy = abs(result['strain_energy_j'] / b['energy'] - 1)
                field = np.linalg.norm(np.array([p['moment_nm_per_m'] for p in samples]) -
                                       b['moment'][1:]) / np.linalg.norm(b['moment'][1:])
                q.check(globalconv <= .0005 and sag <= .02 and energy <= .02 and field <= .05,
                        ('Orthotropic Navier budgets', angle, thickness, sag, energy, field))
                q.rows.append(dict(case='orthotropic_navier', angle=angle, thickness=thickness,
                    mesh=[32, 32], sag_error=sag, energy_error=energy, interior_field_error=float(field),
                    reference_global_convergence=globalconv))
                print('Navier', angle, thickness, sag, field, flush=True)
        for kind, angle, patch in [('clamped', math.pi / 6, None),
                                   ('shelf', -math.pi / 4, [.2, .25, .7, .8])]:
            model = plate(32, 32, thickness=.03, support=kind, orthotropic=orthotropic(),
                          angle=angle, patch=patch)
            result = q.solve(model, 'ritz_' + kind)
            samples = [p for cell in result['cells'] for p in cell['points']
                       if .35 < p['x_m'] < .65 and .35 < p['y_m'] < .65]
            points = np.array([[.5, .5]] + [[p['x_m'], p['y_m']] for p in samples])
            a, b = ritz(model, kind, 20), ritz(model, kind, 24)
            aw, am, _ = a['evaluate'](points)
            bw, bm, _ = b['evaluate'](points)
            conv = max(abs(aw[0] / bw[0] - 1), abs(a['energy'] / b['energy'] - 1))
            fieldconv = np.linalg.norm(am[1:] - bm[1:]) / np.linalg.norm(bm[1:])
            sag = abs(result['nodes'][16 * 33 + 16]['w_m'] / bw[0] - 1)
            energy = abs(result['strain_energy_j'] / b['energy'] - 1)
            field = np.linalg.norm(np.array([p['moment_nm_per_m'] for p in samples]) - bm[1:]) / np.linalg.norm(bm[1:])
            q.check(conv <= .0025 and fieldconv <= .005 and sag <= .02 and energy <= .02 and field <= .05,
                    ('Ritz frozen budgets', kind, conv, fieldconv, sag, energy, field))
            q.rows.append(dict(case='rotated_orthotropic_' + kind, angle=angle, patch=patch,
                sag_error=sag, energy_error=energy, interior_field_error=float(field),
                reference_global_convergence=conv, reference_field_convergence=float(fieldconv)))
            print('Ritz', kind, sag, field, flush=True)
        for profile in ['membrane', 'plate']:
            base = combined(.31, 1) if profile == 'membrane' else plate(4, 4, orthotropic=orthotropic())
            for name, value in [('ex_pa', 0), ('ey_pa', 0), ('gxy_pa', 0), ('nu_xy', 2)]:
                bad = copy.deepcopy(base)
                bad['materials'][0]['orthotropic'][name] = value
                q.refuse(bad, profile + '_invalid_' + name, ['invalid_model'])
            if profile == 'plate':
                for key in ['gxz_pa', 'gyz_pa']:
                    bad = copy.deepcopy(base)
                    del bad['materials'][0]['orthotropic'][key]
                    q.refuse(bad, 'plate_missing_' + key, ['invalid_model'])
        frame = json.loads((ROOT / 'examples/cantilever_nodal.json').read_text())
        frame['materials'][0]['orthotropic'] = orthotropic()
        q.refuse(frame, 'frame_orthotropic_law_explicitly_unsupported', ['unsupported'])
        q.publish(refs)


if __name__ == '__main__':
    main()
