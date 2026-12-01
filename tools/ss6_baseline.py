"""Analytical SS6 entry checks. This does not confer complete SS6 qualification."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile

from ss4.contracts import Refusal
from ss4.native import NativeSession, identity

ROOT = Path(__file__).resolve().parents[1]
CONTRACT = ROOT / 'config/ss6_baseline.json'
OBLIGATIONS = (
    'orthotropic_planar_matrix', 'representative_connected_assemblies',
    'limits_and_stress_localization', 'resource_and_cancellation_bounds',
    'independent_differential_corpus', 'repeated_clean_runs',
    'mcp_saved_result_native_inspection_parity', 'final_qualification_review',
)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def contract():
    value = json.loads(CONTRACT.read_text())
    require(value['schema'] == 'structural_sim_ss6_baseline_contract_v1', 'Contract schema')
    require(set(value['profiles']) == {'frame_2d', 'membrane_2d', 'plate_2d'}, 'Profile matrix')
    require(value['pending_obligations'] == list(OBLIGATIONS), 'Incomplete qualification obligations')
    for group in ('entry_budgets', 'qualification_budgets'):
        require(all(type(v) in (int, float) and math.isfinite(v) and v > 0
                    for v in value[group].values()), 'Invalid accuracy budget')
    return value


def finite_tree(value):
    if isinstance(value, dict):
        for child in value.values():
            finite_tree(child)
    elif isinstance(value, list):
        for child in value:
            finite_tree(child)
    elif isinstance(value, float):
        require(math.isfinite(value), 'Nonfinite result')


def check_response(result, profile, frozen):
    require(result['schema'] == frozen['profiles'][profile] and result['status'] == 'ok',
            'Result schema/status')
    require(result['core_version'] == frozen['core_version'], 'Result core identity')
    finite_tree(result)
    metrics = result['diagnostics'] if profile == 'frame_2d' else result
    budget = frozen['entry_budgets']
    require(0 <= metrics['relative_residual'] <= budget['backward_error'], 'Backward error')
    require(0 <= metrics['force_balance_n'] <= budget['force_floor_n'], 'Force balance')
    require(0 <= metrics['moment_balance_nm'] <= budget['moment_floor_nm'], 'Moment balance')
    require(metrics['strain_energy_j'] > 0, 'Nonpositive strain energy')
    require(math.isclose(2 * metrics['strain_energy_j'], metrics['external_work_j'],
                        rel_tol=budget['relative_response'], abs_tol=budget['energy_floor_j']),
            'Energy/work identity')
    if profile != 'frame_2d':
        require(result['mesh_accuracy_verified'] is False, 'Unexpected mesh accuracy claim')
    return metrics


def run(binary):
    frozen = contract()
    paths = [CONTRACT, Path(__file__).resolve()]
    paths += [ROOT / 'examples' / frozen['examples'][p] for p in frozen['profiles']]
    inputs = {str(p): sha(p) for p in paths}
    native = identity(binary)
    require(native['core_version'] == frozen['core_version'] and
            native['program_version'] == frozen['program_version'], 'Rebaseline source versions')
    cases = []
    budget = frozen['entry_budgets']

    def close(actual, expected, floor):
        require(math.isclose(actual, expected, rel_tol=budget['relative_response'], abs_tol=floor),
                f'Analytical mismatch: {actual} versus {expected}')

    with tempfile.TemporaryDirectory(prefix='structural-ss6-baseline-') as directory:
        work = Path(directory)
        with NativeSession(binary, work) as session:
            for profile in frozen['profiles']:
                model = json.loads((ROOT / 'examples' / frozen['examples'][profile]).read_text())
                if profile == 'plate_2d':
                    # Cylindrical end-couple bending: w(L)=M L^2/(2D), D=Et^3/12.
                    model['gravity_m_s2'] = [0, 0, 0]
                    model['materials'][0]['poisson_ratio'] = 0
                    model['region_supports'] = [dict(id='root', region='edge3', dof_mask=56)]
                    model['loads'] = [dict(id='couple', target='edge1', kind='edge_line',
                                          components=[0, 0, 0, 0, 0, -1], pressure_pa=0)]
                path = work / (profile + '.json')
                path.write_text(json.dumps(model, allow_nan=False))
                inspection = session.call('validate', dict(path=str(path)))
                require(inspection['profile'] == profile, 'Descriptor profile')
                result = session.solve(path)
                metrics = check_response(result, profile, frozen)
                require(session.call('read_result', dict(expected_revision=session.revision)) == result,
                        'Accepted readback differs')
                if profile == 'frame_2d':
                    e = model['materials'][0]['youngs_modulus_pa']
                    section = model['sections'][0]
                    inertia = section['width_m'] * section['height_m'] ** 3 / 12
                    tip = next(n for n in result['nodes'] if n['id'] == 'b')
                    close(tip['uy_m'], -1000 * 2 ** 3 / (3 * e * inertia),
                          budget['displacement_floor_m'])
                    close(result['supports'][0]['fy_n'], 1000, budget['force_floor_n'])
                    close(result['supports'][0]['mz_nm'], 2000, budget['moment_floor_nm'])
                    observable = abs(tip['uy_m'])
                elif profile == 'membrane_2d':
                    strain = 1e6 / model['materials'][0]['youngs_modulus_pa']
                    for node, value in zip(result['mesh']['nodes'], result['nodes']):
                        require(node['id'] == value['id'], 'Generated node identity')
                        close(value['ux_m'], strain * node['x_m'], budget['displacement_floor_m'])
                        close(value['uy_m'], -.25 * strain * node['y_m'],
                              budget['displacement_floor_m'])
                    close(sum(r['fx_n'] for r in result['reactions']), -20000,
                          budget['force_floor_n'])
                    observable = result['panels'][0]['max_displacement_m']
                else:
                    thickness = model['panels'][0]['thickness_m']
                    rigidity = model['materials'][0]['youngs_modulus_pa'] * thickness ** 3 / 12
                    observable = result['panels'][0]['max_displacement_m']
                    close(observable, 2 / rigidity, budget['displacement_floor_m'])
                    for cell in result['cells']:
                        for point in cell['points']:
                            close(point['moment_nm_per_m'][0], 1, budget['moment_floor_nm'])
                            close(point['top_stress_pa'][0], -6 / thickness ** 2,
                                  budget['stress_floor_pa'])
                # Linear load scaling is a static study, never a physical time step.
                doubled = copy.deepcopy(model)
                for load in doubled['loads']:
                    load['components'] = [2 * x for x in load['components']]
                    load['pressure_pa'] *= 2
                path.write_text(json.dumps(doubled, allow_nan=False))
                twice = session.solve(path)
                twice_metrics = check_response(twice, profile, frozen)
                displacement = (twice_metrics['max_nodal_translation_m'] if profile == 'frame_2d'
                                else twice['panels'][0]['max_displacement_m'])
                close(displacement, 2 * observable, budget['displacement_floor_m'])
                close(twice_metrics['strain_energy_j'], 4 * metrics['strain_energy_j'],
                      budget['energy_floor_j'])
                cases.append(dict(profile=profile, model_sha256=hashlib.sha256(
                    json.dumps(model, sort_keys=True, allow_nan=False).encode()).hexdigest(),
                    analytical_response_m=observable, strain_energy_j=metrics['strain_energy_j'],
                    result_sha256=hashlib.sha256(json.dumps(result, sort_keys=True,
                        allow_nan=False).encode()).hexdigest(), checks='analytical_balance_energy_readback_scaling'))
    require(identity(binary) == native, 'Native input drift during baseline')
    require(all(sha(Path(p)) == h for p, h in inputs.items()), 'Qualification input drift')
    return dict(schema='structural_sim_ss6_entry_report_v1', status='baseline_pass',
                ss6_qualified=False, physical_time_advance=False, native_identity=native,
                qualification_inputs=inputs, contract_id=frozen['contract_id'],
                cases=cases, pending_obligations=list(OBLIGATIONS))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output already exists; select a fresh report path')
    try:
        report = run(args.binary.resolve(strict=True))
        with args.output.open('x') as stream:
            json.dump(report, stream, indent=2, sort_keys=True, allow_nan=False)
            stream.write('\n')
    except (Refusal, ValueError, KeyError, OSError) as error:
        print(f'SS6 baseline refused: {error}', file=sys.stderr)
        return 2
    print(f'SS6 entry baseline: {len(report["cases"])} profiles pass; full qualification pending')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
