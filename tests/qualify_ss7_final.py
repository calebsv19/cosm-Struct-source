"""SS7 secondary audit: finite harmonic response and offline-reader integrity.

The continuous reference solves each mass-normalized modal scalar equation in
closed form. It neither calls the native integrator nor duplicates Newmark.
"""
import argparse, copy, json, math, shutil, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from ss4.contracts import Refusal, decode, digest, encode
from ss4.native import NativeSession, identity
from ss4.storage import Workspace
from ss7.inspection import region, history
from ss7.reader import read_attempt, receipt
from ss7.metrics import check_fields

p = argparse.ArgumentParser()
p.add_argument('--binary', type=Path, required=True)
p.add_argument('--workspace', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
a.output.mkdir(parents=True, exist_ok=False)
checks = 0
rows = []
def check(ok, message):
    global checks
    checks += 1
    assert ok, message

def refuse(call, message=None):
    try:
        call()
    except Refusal as error:
        check(error.status == 'corrupt_result' and (message is None or message in error.message), 'Structured corrupt-result refusal')
    else:
        raise AssertionError('Corrupt saved history admitted')

# Four first-mode periods; 121 piecewise-linear sine knots, fixed zero initial
# state. Evaluate complete modal response, not a fitted single-mode surrogate.
model_root = a.output / 'harmonic'
model_root.mkdir()
(model_root / 'model.json').write_bytes((ROOT / 'examples/cantilever_nodal.json').read_bytes())
with NativeSession(a.binary, model_root) as session:
    base = session.call('dynamic_baseline', dict(path='model.json'))
    n = base['free_coordinates']
    m = np.array(base['mass']).reshape(n, n)
    k = np.array(base['stiffness']).reshape(n, n)
    l = np.linalg.cholesky(m)
    inverse_t = np.linalg.solve(l.T, np.eye(n))
    values, vectors = np.linalg.eigh(np.linalg.solve(l, k) @ inverse_t)
    phi = inverse_t @ vectors
    force = phi.T @ np.array(base['reduced_force'])
    frequencies = np.sqrt(values)
    period = 2 * math.pi / frequencies[0]
    duration = 4 * period
    for label, ratio, zeta in [('off_resonance', .7, 0), ('near_resonance', .98, .02), ('finite_undamped_resonance', 1., 0)]:
        drive = ratio * frequencies[0]
        alpha = 2 * zeta * frequencies[0]
        knots = [dict(time_s=duration*i/120, value=math.sin(drive*duration*i/120)) for i in range(121)]
        errors = []
        for steps in [240, 480, 960]:
            result = session.call('transient_probe', dict(path='model.json', dt_s=duration/steps, steps=steps, sample_every=steps//120, initial=dict(kind='zero'), history=dict(knots=knots, interpolation='linear', outside='hold'), damping=dict(alpha_m=alpha, beta_k=0)))
            times = np.array([s['time_s'] for s in result['samples']])
            modal = []
            for omega, load in zip(frequencies, force):
                decay = alpha/2
                wd = math.sqrt(omega*omega-decay*decay)
                if abs(omega-drive) <= 1e-12*omega and alpha == 0:
                    response = load * (np.sin(omega*times)/(2*omega**2)-times*np.cos(omega*times)/(2*omega))
                else:
                    transfer = load / complex(omega*omega-drive*drive, alpha*drive)
                    particular = np.imag(transfer*np.exp(1j*drive*times))
                    c = -transfer.imag
                    d = (-drive*transfer.real+decay*c)/wd
                    response = particular + np.exp(-decay*times)*(c*np.cos(wd*times)+d*np.sin(wd*times))
                modal.append(response)
            reference = (phi @ np.array(modal)).T
            actual = np.array([s['u'] for s in result['samples']])
            error = float(np.max(np.linalg.norm(actual-reference, axis=1))/np.max(np.linalg.norm(reference, axis=1)))
            errors.append(error)
            check(result['maximum_step_relative_residual'] <= 1e-10, 'Harmonic accepted equilibrium')
            check(error < .025, 'Coarse finite harmonic trace budget')
        # Sine interpolation is part of the declared input approximation. The
        # final continuous-sine budget includes this fixed knot error.
        check(errors[-1] < .01 and errors[-1] < errors[0], 'Refined finite harmonic response within1%')
        rows.append(dict(case=label, forcing_ratio=ratio, damping_ratio_first_mode=zeta, duration_s=duration, first_mode_periods=4, history_knots=121, steps=[240,480,960], relative_trace_errors=errors))

# Valid retained histories remain solver-free and read despite source changes.
ws = Workspace(a.workspace)
for kind in ['frame', 'membrane', 'plate']:
    rid = 'playback_' + kind
    saved = history(ws, rid, 'initial')
    check(saved['status'] == 'completed' and len(saved['frames']) == 21, 'Ordinary saved-history read')
    fields = saved['frames'][0]['inspection']
    for bad in ['components', 'panel_id']:
        candidate = copy.deepcopy(fields)
        del candidate['points'][0][bad]
        refuse(lambda: check_fields(candidate))
    if kind == 'membrane':
        for quantity in ['u', 'v', 'a', 'constraint']:
            found = region(ws, rid, 'initial', 80, '', quantity, 2, [-100,-100,100,100])
            check(not found['locations'] and found['minimum'] is None, 'Missing membrane rotation is unavailable')
    # Mutate a private copy only. Even an unsealed, self-hashed prefix may not
    # give two accepted states for one endpoint tick.
    target = a.output / ('corrupt_' + kind)
    shutil.copytree(a.workspace / 'dynamic_runs' / rid, target / 'dynamic_runs' / rid)
    corrupt = Workspace(target)
    base_path = target / 'dynamic_runs' / rid / 'attempts/initial'
    (base_path / 'READY').unlink()
    path = base_path / 'segments/000000.json'
    record = decode(path.read_bytes(), 2*1024*1024)
    record['samples'][-1]['u'][0] += .001
    path.write_bytes(encode(record))
    refuse(lambda: read_attempt(corrupt, rid), 'segment-end sample differs')
    # Initial fields are checked even when selecting tick0 only.
    rpath = target / 'dynamic_runs' / rid / 'receipt.json'
    r = decode(rpath.read_bytes(),32*1024*1024)
    del r['initial_inspection']['inspection']['points'][0]['u']
    rpath.write_bytes(encode(r))
    refuse(lambda: receipt(corrupt, rid), 'Invalid inspected vector')

report = dict(status='pass', scope='SS7.15 secondary qualification', checks=checks, harmonic_cases=rows, native=identity(a.binary), test_sha256=digest(Path(__file__).read_bytes()), numpy=np.__version__)
(a.output / 'report.json').write_bytes(encode(report))
print('SS7 final secondary audit', checks, 'checks PASS')
