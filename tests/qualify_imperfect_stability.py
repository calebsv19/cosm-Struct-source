"""Frozen imperfections, mesh/load-step sensitivity and refusal taxonomy."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import subprocess
import frame_stability_reference as straight
import imperfect_stability_reference as ref


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--probe', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    raw = Path(__file__).with_name('imperfect_stability_contract.json').read_bytes()
    contract = json.loads(raw)
    m, tol = contract['matrix'], contract['tolerances']
    checks, failures, rows, results = 0, [], [], {}

    def check(ok, label):
        nonlocal checks
        checks += 1
        if not ok:
            failures.append(label)

    def near(x, y, absolute, relative, label):
        check(abs(x-y) <= absolute+relative*abs(y), f'{label}: {x:.12g} vs {y:.12g}')

    def run(support, n, a, increments, angle=0):
        key = f'{support}-n{n}-a{a}-k{increments}-r{angle}'
        proc = subprocess.run([str(args.probe), support, str(n), str(a), str(increments), str(angle)], capture_output=True, text=True, timeout=60)
        check(proc.returncode == 0, key+' probe '+proc.stderr)
        if proc.returncode:
            return None
        result = json.loads(proc.stdout)
        (args.output/(key+'.json')).write_text(proc.stdout)
        return result

    for support, n, a, increments in itertools.product(m['supports'], m['members'], m['imperfections_m'], m['increments_per_interval']):
        r = run(support, n, a, increments)
        if r is None:
            continue
        key = support, n, a, increments
        results[key] = r
        discrete_errors, continuum_errors = [], []
        governing = 3*(n if support == 'cantilever' else n//2)+1
        for frame in r['responses']:
            f = frame['factor']
            u = frame['displacement']
            check(frame['lambda'] > 1e-10 and frame['plastic'] == 0, str(key)+' stable elastic')
            check(max(abs(x) for x in frame['balance']) <= tol['force_moment_balance'], str(key)+' force/moment balance')
            if not f:
                check(max(abs(x) for x in u) <= tol['unloaded_displacement_m_rad'], str(key)+' unloaded virgin recovery')
                continue
            want = ref.response(n, support, a, f*straight.euler(support))
            # Lateral translations/rotations are first order in imperfection;
            # axial shortening has a second-order bow contribution, excluded.
            for i, (x, y) in enumerate(zip(u, want)):
                if i % 3:
                    near(x, y, tol['discrete_displacement_absolute_m'], tol['discrete_displacement_relative'], str(key)+f' discrete {f}/{i}')
            discrete_errors.append(abs(u[governing]/want[governing]-1))
            continuum = a*f/(1-f)
            continuum_errors.append(abs(u[governing]/continuum-1))
            if n == 8:
                near(u[governing], continuum, 2e-9, tol['finest_continuum_relative'], str(key)+' continuum')
        refusal = r['numerical_refusal']
        check(refusal['status'] == 'nonconvergence' and refusal['atomic'], str(key)+' numerical refusal rollback')
        check('Mechanism' not in refusal['reason'] and 'Instability' not in refusal['reason'], str(key)+' numerical reason')
        check(r['cancel']['atomic'] and r['cancel']['retry_matches_clone'], str(key)+' cancellation/retry')
        rows.append(dict(support=support, members=n, imperfection_m=a, increments=increments, discrete_max_relative_error=max(discrete_errors), continuum_max_relative_error=max(continuum_errors), peak_added_deflection_m=r['responses'][3]['displacement'][governing], minimum_scaled_eigenvalue=r['responses'][3]['lambda']))

    for (support, n, a, increments), result in results.items():
        fine = results.get((support, n, a, 4))
        mirror = results.get((support, n, -a, increments))
        if not fine or not mirror:
            continue
        for frame, other, reflected in zip(result['responses'], fine['responses'], mirror['responses']):
            for i, (x, y, z) in enumerate(zip(frame['displacement'], other['displacement'], reflected['displacement'])):
                near(x, y, tol['increment_displacement_m'], 0, 'increment '+str((support,n,a,i)))
                near(x, z if i%3 == 0 else -z, tol['mirror_displacement_m_rad'], 0, 'mirror '+str((support,n,a,i)))
    for n in m['members']:
        angle = m['rotation_control_rad']
        rotated = run('cantilever', n, .0002, 4, angle)
        base = results.get(('cantilever', n, .0002, 4))
        if not rotated or not base:
            continue
        for frame, reference in zip(rotated['responses'], base['responses']):
            for i in range(n+1):
                x,y,t = frame['displacement'][3*i:3*i+3]
                for actual, want in zip([math.cos(angle)*x+math.sin(angle)*y, -math.sin(angle)*x+math.cos(angle)*y,t], reference['displacement'][3*i:3*i+3]):
                    near(actual, want, tol['rotation_equivariance_m_rad'], 0, 'rotated objectivity')
    proc = subprocess.run([str(args.probe), 'release'], capture_output=True, text=True, timeout=60)
    check(proc.returncode == 0, 'release probe '+proc.stderr)
    release = json.loads(proc.stdout) if not proc.returncode else None
    if release:
        check(release['initial_lambda'] > 1e-10, 'intact joint initially stable')
        check(release['released_zero_modes'] == 1 and release['released_negative_modes'] == 0, 'released support mechanism')
        # Loss of moment support has a zero mode at zero load. The attempted
        # loaded release can encounter negative geometric work first. Preserve
        # the encountered reason rather than asserting the unloaded label.
        check(release['status'] == 'underconstrained' and
              ('Mechanism' in release['reason'] or 'Instability' in release['reason']), 'actual release refusal')
        check(release['atomic'] and release['last_accepted_factor'] == .1 and not release['failure_committed'], 'event rollback and retained safe factor')
    report = dict(status='failed' if failures else 'passed', contract_sha256=hashlib.sha256(raw).hexdigest(), checks=checks, failures=failures, histories=len(results), rotation_controls=2, rows=rows, release=release)
    (args.output/'qualification.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(dict(status=report['status'], checks=checks, failures=failures, histories=len(results))))
    return bool(failures)


if __name__ == '__main__':
    raise SystemExit(main())
