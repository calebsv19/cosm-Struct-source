"""Fixed independent stability qualification; every declared failed gate fails exit."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import subprocess
import frame_stability_reference as ref


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--probe', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    raw = (Path(__file__).parent/'frame_stability_contract.json').read_bytes()
    contract = json.loads(raw)
    tol, matrix = contract['tolerances'], contract['matrix']
    checks, failures, rows = 0, [], []

    def check(ok, label):
        nonlocal checks
        checks += 1
        if not ok:
            failures.append(label)

    def near(a, b, absolute, relative, label):
        check(abs(a-b) <= absolute+relative*abs(b), f'{label}: {a:.12g} vs {b:.12g}')

    for support, n, fibers in itertools.product(matrix['supports'], matrix['members'], matrix['fibers']):
        key = f'{support}-n{n}-f{fibers}'
        proc = subprocess.run([str(args.probe), support, str(n), str(fibers)], capture_output=True, text=True, timeout=60)
        check(proc.returncode == 0, key+' probe: '+proc.stderr)
        if proc.returncode:
            continue
        r = json.loads(proc.stdout)
        (args.output/(key+'.json')).write_text(proc.stdout)
        native = (r['critical_low_n']+r['critical_high_n'])/2
        independent = ref.critical(n, fibers, support)
        continuum = ref.euler(support)
        near(native, independent, 0, tol['critical_vs_independent_discrete_relative'], key+' critical/discrete')
        check((r['critical_high_n']-r['critical_low_n'])/native <= tol['critical_bisection_relative_width'], key+' bracket width')
        check(r['negative_modes'] == 1, key+' first negative candidate mode')
        K = ref.matrix(n, fibers, support, native*1.01)
        for i, row in enumerate(K):
            for j, want in enumerate(row):
                near(r['candidate_tangent'][i][j], want, tol['matrix_absolute'], tol['matrix_relative'], key+f' Hessian {i}/{j}')
        mode = r['candidate_mode']
        rayleigh = sum(mode[i]*sum(K[i][j]*mode[j] for j in range(len(K))) for i in range(len(K)))
        check(rayleigh < 0, key+' independently negative mode work')
        pre_errors = []
        for response in r['responses']:
            P = response['factor']*continuum
            u = response['displacement']
            want = ref.response(n, fibers, support, P)
            check(response['lambda'] > 1e-10, key+' stable precritical tangent')
            check(response['plastic_strain'] == 0, key+' elastic control')
            for i, (x, y) in enumerate(zip(u, want)):
                near(x, y, tol['rotation_absolute_rad'] if i%3 == 2 else tol['displacement_absolute_m'], tol['precritical_discrete_relative'], key+f' response {i}/{response["factor"]}')
            check(max(abs(x) for x in response['balance']) <= tol['balance_n_nm'], key+f' global balance factor={response["factor"]} increments={response["increments"]}: {response["balance"]}')
            fine = next(x for x in r['responses'] if x['factor'] == response['factor'] and x['increments'] == 4)
            for i, value in enumerate(u):
                near(value, fine['displacement'][i], tol['increment_rotation_rad'] if i%3 == 2 else tol['increment_displacement_m'], 0, key+' increment sensitivity')
            if n == 8 and fibers == 16:
                y, theta = ref.continuum(support, P)
                actual = [u[3*n+1], u[3*n+2]] if support == 'cantilever' else [u[3*(n//2)+1], u[2]]
                for x, w in zip(actual, [y, theta]):
                    error = abs(x/w-1)
                    pre_errors.append(error)
                    check(error <= tol['finest_precritical_continuum_relative'], key+' precritical continuum')
        for label in ['unstable_refusal', 'numerical_refusal']:
            refusal = r[label]
            check(refusal['atomic'], key+' '+label+' rollback')
            if label == 'numerical_refusal':
                check(refusal['nonconvergence'] and not refusal['instability_message'] and not refusal['mechanism_message'], key+' stable numerical refusal distinct')
            else:
                check(refusal['underconstrained'] or refusal['nonconvergence'], key+' supercritical refusal class')
                if refusal['underconstrained']:
                    # Globalization may reach the zero-mode boundary before a
                    # negative trial is the final refusal. Preserve its actual
                    # label; requested endpoint inertia is checked separately.
                    check(refusal['instability_message'] != refusal['mechanism_message'], key+' actual boundary classification')
        if n == 8 and fibers == 16:
            check(abs(native/continuum-1) <= tol['finest_critical_vs_euler_relative'], key+' critical continuum')
            expected = ref.mode_shape(n, support)
            actual = mode[1::3]
            cosine = abs(sum(x*y for x, y in zip(expected, actual)))/math.sqrt(sum(x*x for x in expected)*sum(x*x for x in actual))
            check(cosine >= tol['finest_mode_cosine_min'], key+' first mode shape')
        else:
            cosine = None
        rows.append(dict(support=support, members=n, fibers=fibers, critical_n=native, independent_discrete_n=independent, euler_n=continuum, euler_relative_error=native/continuum-1, finest_precritical_max_error=max(pre_errors, default=None), finest_mode_cosine=cosine, unstable_refusal=r['unstable_refusal']))
    for support, expected in contract['classification']['mechanisms'].items():
        proc = subprocess.run([str(args.probe), support, '4', '16'], capture_output=True, text=True, timeout=30)
        check(proc.returncode == 0, support+' mechanism probe '+proc.stderr)
        if proc.returncode:
            continue
        r = json.loads(proc.stdout)
        (args.output/(support+'.json')).write_text(proc.stdout)
        check(r['zero_modes'] == expected and r['negative_modes'] == 0, support+' mechanism dimension')
        check(r['refusal']['underconstrained'] and r['refusal']['mechanism_message'] and not r['refusal']['instability_message'], support+' mechanism classification')
        check(r['refusal']['atomic'], support+' mechanism rollback')
    result = dict(status='failed' if failures else 'passed', contract_sha256=hashlib.sha256(raw).hexdigest(), checks=checks, failures=failures, column_cases=len(rows), mechanism_cases=2, rows=rows, scope=contract['limits'])
    (args.output/'qualification.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))
    return bool(failures)


if __name__ == '__main__':
    raise SystemExit(main())
