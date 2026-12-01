"""Frozen native mesh/reference-inertia qualification and separate accuracy screen."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import subprocess
import portal_convergence_reference as ref


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--probe', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(); args.output.mkdir(parents=True, exist_ok=False)
    raw = Path(__file__).with_name('portal_convergence_contract.json').read_bytes()
    contract = json.loads(raw); t = contract['tolerances']; h = contract['histories']
    failures = []; checks = 0; cache = {}; operators = []; histories = []; rollbacks = []

    def check(ok, label):
        nonlocal checks
        checks += 1
        if not ok and len(failures) < 80: failures.append(label)

    def near(x, y, absolute, relative, label):
        check(abs(x-y) <= absolute+relative*abs(y), f'{label}: {x:.12g} vs {y:.12g}')

    def run(mode, name, P, dt=.0005, alpha=0, ticks=1, released=None):
        mesh = list(contract['native_meshes']).index(name)
        command = [str(args.probe), mode, 'portal', str(mesh), str(P), str(dt), str(alpha), str(ticks), '0', '0']
        out = subprocess.run(command, input=' '.join(map(str, released)) if released else '', capture_output=True, text=True, timeout=120)
        check(out.returncode == 0, f'probe {command[1:]}: {out.stderr}')
        return json.loads(out.stdout) if not out.returncode else None

    def reference(counts, P):
        key = tuple(counts), P
        if key not in cache:
            u = ref.equilibrium(counts, P); U, g, K = ref.evaluate(counts, u)
            free = ref.free_indices(counts); mass = {}; modes = {}
            for kind in ['diagonal', 'consistent', 'without_rotary']:
                mass[kind] = ref.mass(counts, 'diagonal' if kind == 'diagonal' else 'consistent', rotary=kind != 'without_rotary')
                modes[kind] = ref.first_mode(K, mass[kind], free)
                check(modes[kind][2] <= t['eigen_residual_relative'], f'eigenpair {counts}/{P}/{kind}')
            check(max(abs(g[i]-ref.held(counts, P)[i]) for i in free) < 1e-6, 'independent held equilibrium')
            cache[key] = dict(u=u, U=U, K=K, mass=mass, modes=modes)
        return cache[key]

    # Validate integration independently before any native measurement.
    quadrature = []; rigid = []
    for length in [2., 1., 2/3, .5, .25, .125]:
        for rotary in [False, True]:
            a = ref.local_mass(length, rotary, 4); b = ref.local_mass(length, rotary, 5)
            for row, other in zip(a, b):
                for x, y in zip(row, other): near(x, y, t['quadrature_absolute'], t['quadrature_relative'], 'Gauss order agreement')
        expected = [[0.]*6 for _ in range(6)]
        for i in [0, 3]:
            for j in [0, 3]: expected[i][j] = ref.RHO*ref.beam.A*length*(2 if i == j else 1)/6
        coeff = [[156, 22*length, 54, -13*length], [22*length, 4*length**2, 13*length, -3*length**2], [54, 13*length, 156, -22*length], [-13*length, -3*length**2, -22*length, 4*length**2]]
        for i, gi in enumerate([1, 2, 4, 5]):
            for j, gj in enumerate([1, 2, 4, 5]): expected[gi][gj] = ref.RHO*ref.beam.A*length*coeff[i][j]/420
        actual = ref.local_mass(length, False)
        for row, other in zip(actual, expected):
            for x, y in zip(row, other): near(x, y, t['quadrature_absolute'], t['quadrature_relative'], 'closed-form Hermite mass')
        quadrature.append(dict(length_m=length, matched=True))

    configs = list(contract['native_meshes'].values())+contract['reference_meshes']
    for counts in configs:
        xy = ref.geometry(counts); nd = 3*len(xy)
        tx = [float(i % 3 == 0) for i in range(nd)]; ty = [float(i % 3 == 1) for i in range(nd)]
        spin = [v for x, y in xy for v in [-y, x, 1.]]
        exact_mass = ref.RHO*ref.beam.A*6
        exact_spin = 0.
        for (x, y), (a, b) in zip(xy, xy[1:]):
            length = math.hypot(a-x, b-y)
            exact_spin += ref.RHO*length*(ref.beam.A*(x*x+x*a+a*a+y*y+y*b+b*b)/3+ref.beam.inertia(16))
        Md = ref.mass(counts); Mc = ref.mass(counts, 'consistent')
        for M in [Md, Mc]:
            for v in [tx, ty]: near(ref.quadratic(M, v), exact_mass, 1e-11, t['rigid_energy_relative'], 'total translation mass')
        near(ref.quadratic(Mc, spin), exact_spin, 1e-10, t['rigid_energy_relative'], 'distributed rigid-spin inertia')
        rigid.append(dict(mesh=counts, translation_mass_kg=exact_mass, exact_spin_kg_m2=exact_spin, diagonal_spin_relative_error=ref.quadratic(Md, spin)/exact_spin-1, consistent_spin_relative_error=ref.quadratic(Mc, spin)/exact_spin-1))

    # Fine reference convergence is an acceptance gate; native fidelity is a separate screen.
    fine = []; convergence = []
    for P in contract['physical']['preloads_n_per_corner']:
        rows = []
        for counts in contract['reference_meshes']:
            r = reference(counts, P)
            row = dict(mesh=counts, preload_n=P, frequencies_hz={k:v[0]/(2*math.pi) for k, v in r['modes'].items()}, eigen_residuals={k:v[2] for k, v in r['modes'].items()})
            rows.append(row); fine.append(row)
        for kind, gate in [('consistent', t['reference_consistent_last_change_relative']), ('diagonal', t['reference_diagonal_last_change_relative'])]:
            values = [row['frequencies_hz'][kind] for row in rows]
            changes = [abs(b/a-1) for a, b in zip(values, values[1:])]
            check(changes[-1] <= gate, f'fine {kind} reference change {P}')
            check(changes[-1] <= t['reference_change_ratio_max']*changes[0]+t['reference_change_floor'], f'contracting {kind} reference refinement {P}')
            convergence.append(dict(preload_n=P, mass=kind, relative_changes=changes, last_change_gate=gate))

    zero_compliance = None
    for name, counts in contract['native_meshes'].items():
        for P in contract['physical']['preloads_n_per_corner']:
            r = reference(counts, P); n = run('operators', name, P)
            if n is None: continue
            native = n['equilibrium']; free = ref.free_indices(counts)
            for x, y in zip(native['displacement'], r['u']): near(x, y, t['equilibrium_absolute'], t['equilibrium_relative'], 'held native/reference equilibrium')
            check(native['plastic'] == 0 and native['lambda'] > 1e-10, 'stable elastic held state')
            _, _, K_at_native = ref.evaluate(counts, native['displacement'])
            for i in range(len(r['u'])):
                for j in range(len(r['u'])):
                    near(n['stiffness'][i][j], K_at_native[i][j], t['operator_absolute'], t['operator_relative'], 'loaded native AD tangent')
                    near(n['mass'][i][j], r['mass']['diagonal'][i][j], t['mass_absolute'], t['operator_relative'], 'native reference diagonal mass')
            wn, phin, residual = ref.first_mode(n['stiffness'], n['mass'], free)
            near(wn, r['modes']['diagonal'][0], 0., t['frequency_relative'], 'native/reference eigenfrequency')
            check(residual <= t['eigen_residual_relative'], 'native-operator eigenpair')
            compliance = ref.sway_compliance(r['K'], counts)
            if not P:
                if zero_compliance is None: zero_compliance = compliance
                near(compliance, zero_compliance, 1e-14, t['static_compliance_relative'], 'unloaded static sway compliance mesh invariance')
            fd = wn/(2*math.pi); fc = r['modes']['consistent'][0]/(2*math.pi)
            ff = next(row['frequencies_hz']['consistent'] for row in fine if row['mesh'] == contract['reference_meshes'][-1] and row['preload_n'] == P)
            inertia_factor, discretization_factor = fd/fc, fc/ff
            near(inertia_factor*discretization_factor, fd/ff, 1e-13, 0., 'multiplicative frequency error budget')
            # Same displacement mode: exact matrix kinetic quotient exposes mass error independently of stiffness.
            phi = r['modes']['diagonal'][1]
            qd = ref.quadratic(r['mass']['diagonal'], phi); qc = ref.quadratic(r['mass']['consistent'], phi)
            mass_adjusted_rayleigh = math.sqrt(ref.quadratic(r['K'], phi)/qc)/(2*math.pi)
            near(mass_adjusted_rayleigh/fd, math.sqrt(qd/qc), 0., t['mode_kinetic_consistency_relative'], 'fixed-mode kinetic quotient identity')
            operators.append(dict(mesh=name, counts=counts, preload_n=P, native_diagonal_hz=fd, consistent_same_mesh_hz=fc, without_rotary_hz=r['modes']['without_rotary'][0]/(2*math.pi), fine_consistent_hz=ff, native_relative_error=fd/ff-1, inertia_frequency_factor=inertia_factor, consistent_mesh_frequency_factor=discretization_factor, fixed_mode_diagonal_mass_excess=qd/qc-1, mass_adjusted_fixed_mode_hz=mass_adjusted_rayleigh, static_sway_compliance_m_per_n=compliance, native_eigen_residual=residual, fidelity_screen='accepted' if abs(fd/ff-1) <= t['physical_frequency_screen_relative'] else 'partial'))

    for name, dt, alpha in itertools.product(h['meshes'], h['dt_s'], h['alpha_per_s']):
        counts = contract['native_meshes'][name]; P = h['preload_n']; r = reference(counts, P)
        w, phi, _ = r['modes']['diagonal']; scale = h['seed_peak_sway_m']; free = ref.free_indices(counts)
        released = [v*scale if i in free else 0. for i, v in enumerate(ref.multiply(r['K'], phi))]
        ticks = round(h['duration_s']/dt); n = run('history', name, P, dt, alpha, ticks, released)
        if n is None: continue
        base = n['equilibrium']; held = n['held_load']; Md = r['mass']['diagonal']; norm = ref.quadratic(Md, phi)
        vectors = []; coords = []; energies = []; max_balance = 0.
        for frame in n['frames']:
            check(frame['applied'] == held, 'held force at every tick')
            check(frame['plastic'] == 0 and frame['lambda'] > 1e-10, 'stable elastic history')
            check(frame['time_s'] == frame['tick']*dt, 'tick clock')
            du = [x-y for x, y in zip(frame['displacement'], base['displacement'])]
            vectors.append(du); coords.append(sum(x*y for x, y in zip(ref.multiply(Md, phi), du))/norm)
            energies.append(frame['elastic_j']-base['elastic_j']-sum(F*x for F, x in zip(held, du))+frame['kinetic_j'])
            near(frame['kinetic_j'], ref.quadratic(Md, frame['velocity'])/2, t['energy_absolute'], 1e-8, 'independent kinetic energy')
            if frame['tick']:
                near(frame['external_work_j'], sum(F*(x-y) for F, x, y in zip(held, frame['displacement'], n['frames'][0]['displacement'])), t['energy_absolute'], 1e-8, 'constant dead-load work')
            balance = [0., 0., 0.]
            for i, (x0, y0) in enumerate(ref.geometry(counts)):
                b = [frame['applied'][3*i+j]+frame['reaction'][3*i+j]-frame['inertial'][3*i+j]-frame['damping'][3*i+j] for j in range(3)]
                balance[0] += b[0]; balance[1] += b[1]
                balance[2] += (x0+frame['displacement'][3*i])*b[1]-(y0+frame['displacement'][3*i+1])*b[0]+b[2]
            max_balance = max(max_balance, max(map(abs, balance)))
            check(max(map(abs, balance)) <= t['balance_absolute'], 'global dynamic force/moment')
        initial = energies[0]; q0 = coords[0]; check(initial > 0., 'positive incremental energy')
        near(initial, .5*w*w*norm*q0*q0, t['energy_absolute'], .005, 'initial modal energy')
        scalar = ref.vibration.newmark(w, alpha, dt, ticks, q0); shape_error = energy_error = 0.
        for frame, du, expected, energy in zip(n['frames'], vectors, scalar, energies):
            for x, v in zip(du, phi):
                error = abs(x-v*expected[0]); shape_error = max(shape_error, error/abs(q0))
                check(error <= t['history_absolute']+t['history_normalized']*abs(q0), 'full-vector discrete history')
            defect = energy+frame['damping_work_j']-initial; energy_error = max(energy_error, abs(defect)/initial)
            check(abs(defect) <= t['energy_absolute']+t['energy_relative']*initial, 'incremental energy closure')
            near(frame['energy_balance_j'], defect, t['energy_absolute'], 1e-7, 'public energy ledger')
        analytic_error = max(abs(q-ref.vibration.analytic(w, alpha, i*dt, q0))/abs(q0) for i, q in enumerate(coords))
        if dt == min(h['dt_s']): check(analytic_error <= t['analytical_finest_normalized'], 'finest analytic history')
        if alpha:
            check(energies[-1]/initial <= t['damped_final_fraction'], 'damped final energy')
            check(all(y <= x+t['energy_absolute']+1e-7*initial for x, y in zip(energies, energies[1:])), 'passive energy decay')
        key = f'{name}-dt{dt}-a{alpha}'
        histories.append(dict(key=key, mesh=name, dt_s=dt, alpha=alpha, analytic_normalized_error=analytic_error, shape_normalized_error=shape_error, energy_relative_error=energy_error, maximum_force_moment_error=max_balance, final_energy_fraction=energies[-1]/initial))
        n['frames'] = [frame for frame in n['frames'] if frame['tick'] % (ticks//100) == 0]
        (args.output/(key+'.json')).write_text(json.dumps(n, separators=(',', ':'))+'\n')
    for name, alpha in itertools.product(h['meshes'], h['alpha_per_s']):
        errors = [next(row['analytic_normalized_error'] for row in histories if (row['mesh'], row['dt_s'], row['alpha']) == (name, dt, alpha)) for dt in h['dt_s']]
        check(errors[1] <= t['timestep_ratio']*errors[0]+t['timestep_floor'], 'timestep sensitivity')
    for name in h['meshes']:
        counts = contract['native_meshes'][name]; r = reference(counts, h['preload_n'])
        n = run('stationary', name, h['preload_n'], ticks=100)
        if n:
            for frame in n['frames']:
                for x, y in zip(frame['displacement'], n['equilibrium']['displacement']): near(x, y, t['equilibrium_absolute'], 0., 'held-only stationarity')
        phi = r['modes']['diagonal'][1]; free = ref.free_indices(counts)
        released = [v*h['seed_peak_sway_m'] if i in free else 0. for i, v in enumerate(ref.multiply(r['K'], phi))]
        n = run('rollback', name, h['preload_n'], ticks=10, released=released)
        if n:
            check(n['cancellations'] == 4 and n['state_points_output_atomic'] and n['retry_exact'] and n['held_load_preserved'], 'sampled atomic rollback and exact retry')
            rollbacks.append(dict(mesh=name, **n))
    report = dict(status='failed' if failures else 'passed', checks=checks, failures=failures, contract_sha256=hashlib.sha256(raw).hexdigest(), fidelity_screen_gate=t['physical_frequency_screen_relative'], fidelity_screen='accepted' if all(row['fidelity_screen'] == 'accepted' for row in operators) else 'partial', quadrature=quadrature, rigid_inertia=rigid, fine_references=fine, reference_convergence=convergence, native_operators=operators, histories=histories, rollbacks=rollbacks)
    (args.output/'qualification.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ['status', 'checks', 'failures', 'fidelity_screen']}))
    return bool(failures)


if __name__ == '__main__':
    raise SystemExit(main())
