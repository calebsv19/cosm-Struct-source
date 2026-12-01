"""Verify source/binary drift refusal and successful identity reuse."""
from pathlib import Path
import subprocess
import tempfile

tool = Path(__file__).resolve().parents[1] / 'tools/build_identity.py'
with tempfile.TemporaryDirectory(prefix='structural-provenance-') as name:
    root = Path(name)
    source = root / 'input.txt'; source.write_text('before')
    binary = root / 'binary'; binary.write_bytes(b'fixture')
    output = root / 'identity.json'
    arguments = ['python3', '-B', str(tool), '--output', str(output), '--binary',
                 str(binary), '--compiler', '/usr/bin/clang', '--flags', 'fixture',
                 '--inputs', str(source)]

    def run(mode, code=0):
        result = subprocess.run(arguments + ['--mode', mode], capture_output=True, timeout=10)
        assert result.returncode == code, (mode, result.stderr)

    run('capture')
    source.write_text('changed'); run('finalize', 1)
    run('capture'); run('finalize'); run('verify')
    binary.write_bytes(b'drift'); run('verify', 1)
print('build identity: source/binary drift refusal and valid reuse pass')
