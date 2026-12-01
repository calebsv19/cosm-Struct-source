"""Qualification guard checks plus the real three-profile entry workflow."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import ss6_baseline as baseline


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', type=Path, required=True)
    binary = parser.parse_args().binary.resolve()
    checks = 0

    def check(value):
        nonlocal checks
        assert value
        checks += 1

    def refused(call):
        try:
            call()
        except (ValueError, baseline.Refusal):
            check(True)
        else:
            raise AssertionError('Expected refusal')

    frozen = baseline.contract()
    metrics = dict(relative_residual=1e-14, force_balance_n=1e-10,
                   moment_balance_nm=1e-10, strain_energy_j=2, external_work_j=4)
    good = dict(schema=frozen['profiles']['plate_2d'], status='ok',
                core_version=frozen['core_version'], mesh_accuracy_verified=False, **metrics)
    for key, value in [('relative_residual', 1e-2), ('force_balance_n', 1),
                       ('moment_balance_nm', 1), ('strain_energy_j', 0),
                       ('external_work_j', 3), ('mesh_accuracy_verified', True),
                       ('schema', 'wrong'), ('core_version', 'wrong')]:
        bad = copy.deepcopy(good)
        bad[key] = value
        refused(lambda: baseline.check_response(bad, 'plate_2d', frozen))
    bad = copy.deepcopy(good)
    bad['field'] = [dict(stress=float('nan'))]
    refused(lambda: baseline.check_response(bad, 'plate_2d', frozen))

    with tempfile.TemporaryDirectory(prefix='ss6-entry-test-') as directory:
        root = Path(directory)
        contract_path = root / 'contract.json'
        for edit in ('obligation', 'profile', 'budget'):
            bad = copy.deepcopy(frozen)
            if edit == 'obligation':
                bad['pending_obligations'].pop()
            elif edit == 'profile':
                del bad['profiles']['frame_2d']
            else:
                bad['entry_budgets']['relative_response'] = -1
            contract_path.write_text(json.dumps(bad))
            with patch.object(baseline, 'CONTRACT', contract_path):
                refused(baseline.contract)
        output = root / 'report.json'
        command = [sys.executable, '-B', str(ROOT / 'tools/ss6_baseline.py'),
                   '--binary', str(binary), '--output', str(output)]
        process = subprocess.run(command, capture_output=True, text=True, timeout=120)
        check(process.returncode == 0)
        report = json.loads(output.read_text())
        check(report['status'] == 'baseline_pass' and report['ss6_qualified'] is False)
        check(set(c['profile'] for c in report['cases']) == set(frozen['profiles']))
        check(report['pending_obligations'] == list(baseline.OBLIGATIONS))
        check(report['physical_time_advance'] is False)
        original = output.read_bytes()
        check(subprocess.run(command, capture_output=True, timeout=30).returncode == 2)
        check(output.read_bytes() == original)
        # A changed binary must refuse before executing numerical work or publishing success.
        changed = root / 'changed/bin/structural_sim'
        changed.parent.mkdir(parents=True)
        shutil.copy2(binary, changed)
        shutil.copy2(binary.parent.parent / 'build_identity.json', changed.parent.parent)
        with changed.open('ab') as stream:
            stream.write(b'changed')
        command[command.index('--binary') + 1] = str(changed)
        command[command.index('--output') + 1] = str(root / 'refused.json')
        check(subprocess.run(command, capture_output=True, timeout=30).returncode == 2)
        check(not (root / 'refused.json').exists())
    print(f'SS6 entry: {checks} guard/workflow checks passed')


if __name__ == '__main__':
    main()
