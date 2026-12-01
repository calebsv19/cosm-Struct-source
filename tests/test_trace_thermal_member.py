"""Exercise the owner command against the retained TS10-A p102 case supplied on argv."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def sha(data):
    return hashlib.sha256(data).hexdigest()


def write(path, value):
    path.write_text(json.dumps(value, sort_keys=True, separators=(',', ':'))+'\n')


def run_test(workspace, command):
    member = 'ts4_m_dd76659ee0a60828d66a5919_0'
    source = workspace/'thermal_runs/p102'
    with tempfile.TemporaryDirectory(prefix='member-trace-test-') as tmp:
        for mode in ('healthy', 'reference', 'sample', 'stale', 'producer'):
            folder = Path(tmp)/mode/'thermal_runs/p102'
            shutil.copytree(source, folder)
            extra = []
            if mode in ('reference', 'sample'):
                name = 'case-0-thermal.json' if mode == 'reference' else 'times.json'
                data = json.loads((folder/name).read_bytes())
                if mode == 'reference':
                    row = next(x for x in data['members'] if x['member'] == member)
                    row['stress_free_temperature_k'] = 0
                else:
                    data[0]['sources'][0]['sample'] = 39
                write(folder/name, data)
                receipt = json.loads((folder/'receipt.json').read_bytes())
                receipt['files'][name] = sha((folder/name).read_bytes())
                write(folder/'receipt.json', receipt)
                (folder/'READY').write_text(sha((folder/'receipt.json').read_bytes())+'\n')
            elif mode == 'stale':
                with (folder/'source-hot.json').open('ab') as f:
                    f.write(b' ')
            elif mode == 'producer':
                producer = folder.parents[1]/'changed-export.json'
                producer.write_bytes((folder/'source-hot.json').read_bytes()+b' ')
                extra = ['--current-source', str(producer)]
            result = subprocess.run([sys.executable,'-B',command,'--workspace',folder.parents[1],
                                     '--request','p102','--member',member,'--time','400',*extra],
                                    capture_output=True, text=True, timeout=30)
            if mode == 'healthy':
                assert result.returncode == 0, result.stderr
                trace = json.loads(result.stdout)
                assert trace['sample'] == 40 and trace['authored_reference_k'] == 293.15
                assert abs(trace['recorded_local_axial_displacement_m'] - 3.503679343429326e-5) < 2e-11
                assert abs(trace['recorded_local_axial_displacement_m'] - trace['free_expansion_m']) < 2e-11
            else:
                assert result.returncode == 2 and not result.stdout
                error = json.loads(result.stderr)
                expected = {'reference': ('case-0-thermal.json','stress_free_temperature_k','293.15'),
                            'sample': ('times.json','sample = 39','requires 40'),
                            'stale': ('source-hot.json','expected SHA256'),
                            'producer': ('changed-export.json','source-hot.json','SHA256')}
                assert all(s in error['message'] for s in expected[mode]), error
                assert error['status'] == ('stale_input' if mode in ('stale','producer') else 'connection_mismatch')
            print(mode, 'PASS')


if __name__ == '__main__':
    run_test(Path(sys.argv[1]), Path(__file__).resolve().parents[1]/'tools/trace_thermal_member.py')
