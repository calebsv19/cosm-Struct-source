"""Check two-run review against the five bounded native qualification workspaces."""
import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


def run(command, baseline, candidate, *flags, code=0):
    result = subprocess.run([sys.executable, '-B', command, '--baseline', baseline, '--candidate', candidate,
                             '--baseline-request', 'p102', '--candidate-request', 'p102', '--time', '400',
                             '--member', 'ts4_m_dd76659ee0a60828d66a5919_0', *flags],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == code, (result.stdout, result.stderr)
    return json.loads(result.stderr if code == 2 else result.stdout)


def reseal(folder, name, edit):
    def save(path, value):
        path.write_text(json.dumps(value, separators=(',', ':'), sort_keys=True)+'\n')
    path = folder / name
    data = json.loads(path.read_bytes())
    edit(data)
    save(path, data)
    receipt = folder/'receipt.json'
    data = json.loads(receipt.read_bytes())
    data['files'][name] = hashlib.sha256(path.read_bytes()).hexdigest()
    save(receipt, data)
    (folder/'READY').write_text(hashlib.sha256(receipt.read_bytes()).hexdigest()+'\n')


def check(studies, command):
    baseline = studies/'baseline'
    assert not run(command,baseline,baseline)['changes']
    edit = run(command, baseline, studies/'reference','--expect-free-delta')
    assert edit['first_selected_difference']['field'] == 'authored_reference_k'
    assert edit['baseline']['source_sha256'] == edit['candidate']['source_sha256']
    assert abs(edit['observed_axial_delta_m'] + 30e-6) < 2e-11
    bad = run(command,baseline,studies/'adapter_defect',code=2)
    assert 'candidate: case-0-thermal.json' in bad['message'] and '293.15' in bad['message']
    rotated = studies/'rotated'
    assert run(command,baseline,rotated,code=2)['status'] == 'incomparable'
    review = run(command,rotated,studies/'world_x','--expect-axial-load','tip',code=1)
    assert len(review['failures']) == 1 and 'candidate:' in review['failures'][0]
    for side, axial, transverse in [('baseline',0.1,0),('candidate',0.06,0.08)]:
        f = review[side]['force']
        assert abs(f['magnitude_n']-0.1)<1e-12
        assert abs(f['projection_on_member_n']-axial)<1e-12 and abs(f['transverse_n']-transverse)<1e-12
    # Independent axial compliance of the 0.25 m unloaded-side segment, E=200 GPa and A=1e-4 m².
    assert abs(review['observed_axial_delta_m'] - 0.25*(-0.04)/(2e11*1e-4)) < 2e-11
    for mode in ('sample','stale','frame'):
        with tempfile.TemporaryDirectory() as scratch:
            candidate = Path(scratch)/'candidate'
            shutil.copytree(rotated, candidate)
            base = candidate/'thermal_runs/p102'
            if mode == 'stale':
                with (base/'source-hot.json').open('ab') as f:
                    f.write(b' ')
            elif mode == 'sample':
                reseal(base,'times.json', lambda d: d[0]['sources'][0].update(sample=39))
            else:
                def swap_axes(data):
                    for n in data['result']['nodes']:
                        u = n['displacement']
                        u[0],u[1] = u[1],u[0]
                reseal(base,'case-0.json',swap_axes)
            refusal = run(command,rotated,candidate,code=2)
            expected={'stale':'source-hot.json','sample':'requires 40','frame':'world endpoint displacements project'}
            assert 'candidate:' in refusal['message'] and expected[mode] in refusal['message'], refusal
    print('Same-run, +10 K, adapter, geometry, equal-force direction, analytical axial response, sample, stale and swapped-axis checks passed.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('studies',type=Path)
    parser.add_argument('--command',type=Path,default=Path(__file__).resolve().parents[1]/'tools/review_thermal_member.py')
    args = parser.parse_args()
    check(args.studies,args.command)
