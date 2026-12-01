"""Audit source-bound SS6 evidence; never reinterpret legacy runtime flags."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from ss4.storage import Workspace
from ss4.results import read_run
from qualify_ss6_corpus import compare


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read(path):
    return json.loads(Path(path).read_text())


def current(inputs):
    for path, expected in inputs.items():
        assert sha(path) == expected, ('source drift', path)


def continuum_rows(name, report):
    """Coarse refinement rows establish trends, not finest-mesh accuracy."""
    if name == 'membrane_continuum':
        rows = [r for r in report['bending'] if r['nx'] == 64]
        rows += [r for r in report['racking'] if r['nx'] == 32]
        assert len(rows) == 3
        ref = report['racking_reference']
        assert abs(ref['coarse_topmean'] / ref['fine_topmean'] - 1) <= .0025
        assert abs(ref['coarse_energy'] / ref['fine_energy'] - 1) <= .0025
        assert ref['field_refinement_error'] <= .005
    elif name == 'plate_continuum':
        rows = [r for r in report['cases'] if r.get('kind') != 'navier_refinement'
                or r['mesh'] == [32, 32]]
        assert len(rows) == 29
    elif name == 'orthotropic':
        rows = [r for r in report['cases'] if r['case'] in
                ['orthotropic_navier', 'rotated_orthotropic_clamped',
                 'rotated_orthotropic_shelf'] or
                r['case'] == 'orthotropic_racking' and r['mesh'] == [32, 16]]
        assert len(rows) == 11
    else:
        return []
    for row in rows:
        for key in ['movement_error', 'sag_error', 'energy_error']:
            if key in row:
                assert 0 <= row[key] <= .02, (name, key, row)
        for key in ['interior_stress_rms_error', 'interior_moment_rms_error',
                    'interior_field_error']:
            if key in row:
                assert 0 <= row[key] <= .05, (name, key, row)
        for key, budget in [('reference_global_convergence', .0025),
                            ('reference_field_convergence', .005),
                            ('reference_order_convergence', .0005)]:
            if key in row:
                assert 0 <= row[key] <= budget, (name, key, row)
    return rows


def audit(evidence, fresh):
    fourth = evidence / 'ss6-checkpoint4-2026-10-14'
    hashes = read(fourth / 'retained_hashes.json')
    for path, expected in hashes.items():
        assert sha(fourth / path) == expected, ('evidence drift', path)
    corpus = read(fourth / 'corpus/corpus.json')
    assert corpus['status'] == 'pass' and corpus['repeats'] == 2
    assert corpus['exact_repeated_native_cases'] == 78
    current(corpus['source_inputs'])
    current(read(fourth / 'gui_identity.json')['inputs'])
    expected = {'frame': 3072, 'membrane_discrete': 4864,
                'membrane_continuum': 519, 'membrane_boundaries': 47,
                'plate_discrete': 10850, 'plate_continuum': 101,
                'plate_modes': 576, 'plate_behavior': 272,
                'orthotropic': 3326, 'assemblies': 13878}
    assert len(corpus['suites']) == 20
    assert {(r['repeat'], r['suite']) for r in corpus['suites']} == {
        (repeat, name) for repeat in ['A', 'B'] for name in expected}
    matrix = []
    for name, count in expected.items():
        values = []
        for repeat in ['A', 'B']:
            path = fourth / 'corpus' / repeat / name / 'report.json'
            receipt = next(r for r in corpus['suites']
                           if r['suite'] == name and r['repeat'] == repeat)
            assert sha(path) == receipt['sha256']
            value = read(path)
            assert value.get('checks', value.get('comparisons')) == count
            if 'qualification_sources' in value:
                current(value['qualification_sources'])
            values.append(value)
        compare(*values, name)
        rows = values[0].get('cases', values[0].get('element_cases',
                               values[0].get('studies')))
        # Continuum report is a named collection, not an empty case array.
        if rows is None:
            assert name == 'membrane_continuum'
            coverage = ['bending', 'racking', 'orthotropic', 'resource']
            assert all(k in values[0] for k in coverage)
        else:
            assert rows
            coverage = rows
        matrix.append(dict(suite=name, checks_per_repeat=count,
                           declared_cases=coverage, repeats=2,
                           accuracy_scope='Selected admitted cases; coarse refinement rows prove trends only',
                           continuum_accuracy_rows=continuum_rows(name, values[0])))
    # Re-audit the declared strict/sanitizer slice coverage and numerical source.
    slices = [('ss6-checkpoint2-2026-10-14', 'orthotropic', 45, 3326,
               ['orthotropic.json', 'orthotropic-sanitizer.json']),
              ('ss6-checkpoint2-2026-10-14', 'assemblies', 22, 13878,
               ['assemblies.json', 'assemblies-sanitizer.json']),
              ('ss6-checkpoint3-2026-10-14', 'limits', 33, 339,
               ['limits-strict.json', 'limits-sanitizer.json']),
              ('ss6-checkpoint3-2026-10-14', 'resources', 22, 97,
               ['resources-strict.json', 'resources-sanitizer.json'])]
    slice_rows = []
    for folder, name, cases, checks, files in slices:
        for filename in files:
            value = read(evidence / folder / filename)
            assert value['status'] == 'pass' and len(value['cases']) == cases
            assert value['checks'] == checks
            current(value['qualification_sources'])
        slice_rows.append(dict(slice=name, cases=cases, checks_per_build=checks,
                               builds=['strict', 'ASan/UBSan']))
    frozen = read(evidence / 'ss6-entry-2026-10-14/frozen-contract.json')
    assert frozen == read(ROOT / 'config/ss6_baseline.json')
    for filename in ['strict-baseline.json', 'sanitize-baseline.json']:
        value = read(evidence / 'ss6-entry-2026-10-14' / filename)
        assert value['status'] == 'baseline_pass' and len(value['cases']) == 3
    workflow = read(fourth / 'workflow.json')
    assert workflow['status'] == 'headless_parity_pass' and workflow['checks'] == 138
    assert len(workflow['cases']) == 6
    parity = read(fourth / 'native-parity.json')
    assert parity['status'] == 'pass' and parity['checks'] == 17808
    assert {r['profile'] for r in parity['profiles']} == {'frame', 'membrane', 'plate'}
    for profile in ['frame', 'membrane', 'plate']:
        assert (fourth / (profile + '-window.png')).read_bytes()[:8] == b'\x89PNG\r\n\x1a\n'
    navigation = read(fourth / 'navigation.json')
    assert navigation['navigation_stage'] == 5 and navigation['same_camera']
    assert navigation['shared_baseline_high'] == 2 * navigation['auto_baseline_high']
    assert read(fourth / 'lifecycle.json')['passed']
    ws = Workspace(fourth / 'workspace')
    for request in ['frame', 'membrane', 'plate', 'frame_worker',
                    'membrane_worker', 'plate_worker', 'native_run',
                    'native_cancel', 'native_quit']:
        run = read_run(ws, request)
        assert run['status'] == ('cancelled' if request in
                                ['native_cancel', 'native_quit'] else 'completed')
        assert not (ws.root / 'runs' / request / 'LOCK').exists()
    assert read(fourth / 'native-worker-parity.json')['status'] == 'pass'
    gates = read(fresh / 'verification.json')
    assert gates['status'] == 'pass' and all(r['exit_code'] == 0 for r in gates['commands'])
    for row in gates['commands']:
        assert sha(fresh / row['log']) == row['log_sha256']
    for kind, path in [('strict', fresh / 'build'), ('sanitized', fresh / 'build/sanitize')]:
        identity = read(path / 'build_identity.json')
        current(identity['inputs'])
        assert sha(path / 'bin/structural_sim') == identity['binary_sha256']
        for name, cases, checks in [('limits', 33, 339), ('resources', 22, 97)]:
            result = read(fresh / (name + '-' + kind + '.json'))
            assert result['status'] == 'pass' and len(result['cases']) == cases
            assert result['checks'] == checks
            current(result['qualification_sources'])
    return dict(matrix=matrix, slices=slice_rows, contract=frozen,
                source_inputs=corpus['source_inputs'], fresh_gates=gates,
                evidence_sha256=sha(fourth / 'retained_hashes.json'))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--fresh-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    assert not args.output.exists(), 'Select a fresh final report path'
    result = audit(args.evidence.resolve(), args.fresh_root.resolve())
    result.update(schema='structural_sim_ss6_final_qualification_v1', status='pass',
                  scope='declared linear planar static matrix on this macOS host',
                  ss6_qualified=True, remaining_obligations=[],
                  next_boundary='Pause before SS7',
                  reviewer_source_sha256=sha(__file__),
                  evidence_root=str(args.evidence.resolve()),
                  legacy_flags='Historical entry/slice flags unchanged; this report owns SS6 completion',
                  exclusions=result['contract']['excluded'] + [
                      'arbitrary mesh accuracy', 'exact-joint individual force allocation',
                      'calibrated plywood layups or product capacity', 'human product acceptance',
                      'canonical adoption, release, installation and remote worker qualification'])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print('SS6.10 final qualification PASS; declared static scope; stop before SS7')


if __name__ == '__main__':
    main()
