"""Fixed nonuniform plastic bending qualification; every failed gate fails exit."""
import argparse
import hashlib
import itertools
import json
from pathlib import Path
import subprocess
import nonuniform_bending_reference as ref


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--probe', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    raw = (Path(__file__).parent/'nonuniform_bending_contract.json').read_bytes()
    contract = json.loads(raw)
    t = contract['tolerances']
    checks, failures, runs, summaries, budgets = 0, [], [], [], []

    def check(ok, label):
        nonlocal checks
        checks += 1
        if not ok:
            failures.append(label)

    def near(x, y, absolute, label, relative=None):
        rel = t['discrete_relative'] if relative is None else relative
        check(abs(x-y) <= absolute+rel*abs(y), f'{label}: {x:.12g} vs {y:.12g}')

    def budget(error, limit, label):
        budgets.append(dict(label=label, error=error, limit=limit, passed=error <= limit))
        check(error <= limit, f'{label}: {error:.9g} > {limit:.9g}')

    continuous = {}
    for case in contract['matrix']['cases']:
        coarse, fine = ref.continuous(case, 4096), ref.continuous(case, 8192)
        continuous[case] = fine
        for phase, (a, b) in enumerate(zip(coarse, fine)):
            for key in ['elastic_j', 'hardening_j', 'dissipation_j', 'internal_work_j']:
                near(a[key], b[key], t['reference_refinement_absolute'], f'reference {case}/{phase}/{key}', t['reference_refinement_relative'])
            for i, (x, y) in enumerate(zip(a['samples'], b['samples'])):
                for j in [1, 2, 3]:
                    near(x[j], y[j], t['reference_refinement_absolute'], f'reference {case}/{phase}/sample{i}/{j}', t['reference_refinement_relative'])
    (args.output/'continuous-reference.json').write_text(json.dumps(continuous)+'\n')
    references = {}
    matrix = contract['matrix']
    for case, n, fibers, inc in itertools.product(matrix['cases'], matrix['members'], matrix['fibers'], matrix['increments_per_leg']):
        key = f'{case}-n{n}-f{fibers}-i{inc}'
        proc = subprocess.run([str(args.probe), case, str(n), str(fibers), str(inc)], capture_output=True, text=True, timeout=30)
        check(proc.returncode == 0, key+' probe refusal: '+proc.stderr.strip())
        if proc.returncode:
            continue
        r = json.loads(proc.stdout)
        (args.output/(key+'.json')).write_text(proc.stdout)
        runs.append(r)
        wanted = references.setdefault((case, n, fibers), ref.discrete(n, fibers, case))
        check(len(r['frames']) == 6, key+' six matching physical waypoints')
        near(r['physical_mass_kg'], 3.925, 1e-12, key+' same physical mass', 0)
        counts = []
        for phase, (state, expected) in enumerate(zip(r['frames'], wanted)):
            label = key+f'/phase{phase}'
            check(state['phase'] == phase, label+' physical branch')
            near(state['factor'], ref.FACTORS[phase], 0, label+' same load factor', 0)
            force = ref.PEAKS[case]*ref.FACTORS[phase]
            for j, y in enumerate([0., -force, -force*ref.L]):
                near(state['support'][j], y, t['moment_absolute_nm'] if j == 2 else t['force_absolute_n'], label+' reaction')
            check(max(abs(x) for x in state['balance']) <= t['balance_n_nm'], label+' equilibrium balance')
            for key_energy in ['elastic_j', 'hardening_j', 'dissipation_j', 'internal_work_j']:
                near(state[key_energy], expected[key_energy], t['energy_absolute_j'], label+'/'+key_energy)
            for i, point in enumerate(expected['nodes']):
                for j, y in enumerate(point):
                    near(state['displacement'][3*i+j], y, t['rotation_absolute_rad'] if j == 2 else t['displacement_absolute_m'], label+f'/node{i}/{j}')
            for i, sample in enumerate(expected['samples']):
                for j, y in enumerate(sample):
                    absolute = t['curvature_absolute_per_m'] if j == 3 else (t['rotation_absolute_rad'] if j == 2 else t['displacement_absolute_m'])
                    near(state['samples'][i][j], y, absolute, label+f'/sample{i}/{j}')
            yielded = []
            for g, section in enumerate(expected['sections']):
                actual = state['sections'][g]
                for field, absolute in [('x_m', 1e-14), ('curvature_per_m', t['curvature_absolute_per_m']), ('moment_nm', t['moment_absolute_nm'])]:
                    near(actual[field], section[field], absolute, label+'/'+field)
                near(actual['axial_n'], 0, t['force_absolute_n'], label+'/section axial')
                has_history = actual['q_max'] > t['yielded_history_q_threshold']
                check(has_history == section['yielded'], label+f'/section{g} yielded history')
                yielded.append(has_history)
                for f, expected_point in enumerate(section['points']):
                    actual_point = state['points'][g*fibers+f]
                    for j in range(4):
                        near(actual_point[j], expected_point[j], t['material_stress_absolute_pa'] if j == 3 else t['material_strain_absolute'], label+'/material point')
            counts.append(sum(yielded))
            for e in range(n):
                x0, x1 = ref.L*e/n, ref.L*(e+1)/n
                ends = [0., -force, -force*(ref.L-x0), 0., force, force*(ref.L-x1)]
                for j, y in enumerate(ends):
                    near(state['end_forces'][e][j], y, t['moment_absolute_nm'] if j % 3 == 2 else t['force_absolute_n'], label+'/end force')
            # Locate a bracket for the discrete section history front. It is not
            # a claim that a physical surface first yielded at a Gauss point.
            last = max([s['x_m'] for s, flag in zip(state['sections'], yielded) if flag], default=0.)
            next_elastic = min([s['x_m'] for s, flag in zip(state['sections'], yielded) if not flag and s['x_m'] >= last], default=ref.L)
            peak_factor = max(ref.FACTORS[:phase+1])
            discrete_front = ref.yield_front(ref.PEAKS[case]*peak_factor, fibers)
            continuum_front = ref.yield_front(ref.PEAKS[case]*peak_factor)
            check(last-1e-12 <= discrete_front <= next_elastic+1e-12, label+' discrete front bracket')
            state['front'] = dict(bracket_m=[last, next_elastic], estimate_m=(last+next_elastic)/2 if any(yielded) else 0., discrete_reference_m=discrete_front, continuous_reference_m=continuum_front)
            if case == 'plastic' and n == 8 and fibers == 16 and inc == 8:
                budget(abs(state['front']['estimate_m']-continuum_front)/ref.L, t['finest_section_front_absolute_span_fraction'], label+' front estimate/span')
                budget(abs(discrete_front-continuum_front)/ref.L, t['finest_section_front_absolute_span_fraction'], label+' section front/span')
        check(counts[0] <= counts[1] <= counts[2] <= counts[3], key+' monotonic yielded spread')
        check(counts[3] == counts[4] == counts[5], key+' retained yielded history on unloading')
        for peak, residual in zip(r['frames'][3]['points'], r['frames'][5]['points']):
            for j in [1, 2]:
                near(peak[j], residual[j], t['material_strain_absolute'], key+' no reverse plastic flow on declared unload')
        onset = r['sampled_onset']
        expected_force = ref.onset_moment(fibers)/(ref.L-ref.L/n*(.5-1/(12**.5)))
        check(onset['low_force_n'] < expected_force < onset['high_force_n'], key+' sampled onset bracket')
        check(onset['low_q'] <= t['yielded_history_q_threshold'] < onset['high_q'], key+' observed onset transition')
        row = dict(case=case, members=n, fibers=fibers, increments=inc, yielded_sections=counts, sampled_onset_force_n=(onset['low_force_n']+onset['high_force_n'])/2, continuum_onset_force_n=ref.onset_moment()/ref.L)
        if n == 8 and fibers == 16 and inc == 8:
            budget(abs(row['sampled_onset_force_n']/row['continuum_onset_force_n']-1), t['finest_onset_force_relative'], key+' sampled onset vs surface')
            for phase in [3, 5]:
                state, exact = r['frames'][phase], continuous[case][phase]
                if case == 'elastic' and phase == 5:
                    for sample in state['samples']:
                        for j in [1, 2]:
                            near(sample[j], 0, t['displacement_absolute_m'], key+' zero elastic unload', 0)
                    continue
                limit = t['finest_elastic_shape_relative'] if case == 'elastic' else t['finest_peak_shape_relative' if phase == 3 else 'finest_residual_shape_relative']
                errors = []
                for i in range(1, 17):
                    for j in [1, 2]:
                        error = abs(state['samples'][i][j]/exact['samples'][i][j]-1)
                        errors.append(error)
                        budget(error, limit, key+f'/phase{phase} continuum sample{i}/{j}')
                row['peak_shape_max_error' if phase == 3 else 'residual_shape_max_error'] = max(errors)
            if case == 'plastic':
                for name in ['elastic_j', 'hardening_j', 'dissipation_j', 'internal_work_j']:
                    for phase in [3, 5]:
                        x, y = r['frames'][phase][name], continuous[case][phase][name]
                        error = abs(x/y-1)
                        budget(error, t['finest_dissipation_relative'] if name == 'dissipation_j' else t['finest_energy_relative'], key+f'/phase{phase} continuum '+name)
            defect = r['frames'][5]['external_trapezoid_j']-r['frames'][5]['internal_work_j']
            row['external_work_defect_j'] = defect
            budget(abs(defect)/r['frames'][3]['internal_work_j'], t['external_work_error_over_peak_material_work'], key+' external work integration')
        # Compact trends for every coarse and fine configuration.
        for phase, prefix in [(3, 'peak'), (5, 'residual')]:
            row[prefix+'_tip_m'] = r['frames'][phase]['samples'][-1][1]
        row['dissipation_j'] = r['frames'][5]['dissipation_j']
        row['front_peak'] = r['frames'][3]['front']
        summaries.append(row)
    for run in runs:
        base = next(x for x in runs if (x['case'], x['members'], x['fibers'], x['increments']) == (run['case'], run['members'], run['fibers'], 8))
        for x, y in zip(run['frames'], base['frames']):
            for sx, sy in zip(x['samples'], y['samples']):
                for j in [0, 1, 2]:
                    near(sx[j], sy[j], t['increment_shape_absolute'], 'increment shape', 0)
            for name in ['elastic_j', 'hardening_j', 'dissipation_j']:
                near(x[name], y[name], t['increment_energy_absolute_j'], 'increment energy', 0)
    result = dict(status='failed' if failures else 'passed', contract_sha256=hashlib.sha256(raw).hexdigest(), cases=len(runs), checks=checks, failures=failures, accuracy_budgets=budgets, summaries=summaries, limits=contract['limits'])
    (args.output/'qualification.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(dict(status=result['status'], cases=len(runs), checks=checks, failures=failures)))
    return bool(failures)


if __name__ == '__main__':
    raise SystemExit(main())
