"""Verify Structural's accepted numerical and GUI source sets before consuming them."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / 'config/shared_adoption.json'


def verify_files(root, expected):
    for name, digest in expected.items():
        path = root / name
        if path.is_symlink() or not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError('Accepted shared input drift: ' + str(path))


def verify_shared(root):
    manifest = json.loads(MANIFEST.read_text())
    verify_files(root, manifest['workspace_shared'])
    for module in manifest['modules']:
        for part in ('src', 'include'):
            for path in (root / 'core' / module / part).rglob('*'):
                if path.is_file() and str(path.relative_to(root)) not in manifest['workspace_shared']:
                    raise ValueError('Unrecorded shared source: ' + str(path))
    return manifest


def gui_inputs(source, output, shared, *, additional_files=None):
    manifest = verify_shared(shared)
    expected = manifest['gui_inputs']
    for name, digest in (additional_files or {}).items():
        if name in expected and expected[name] != digest:
            raise ValueError('Conflicting pinned GUI source: ' + name)
        expected[name] = digest
    verify_files(source, expected)
    actual = {str(p.relative_to(source)) for p in source.rglob('*') if p.is_file() and 'build' not in p.relative_to(source).parts}
    if actual != set(expected):
        raise ValueError('Unrecorded GUI source inputs')
    if output.exists():
        verify_files(output, expected)
        actual = {str(p.relative_to(output)) for p in output.rglob('*') if p.is_file() and 'build' not in p.relative_to(output).parts}
        if actual != set(expected):
            raise ValueError('Unrecorded copied GUI inputs')
    else:
        output.mkdir(parents=True)
        for name in expected:
            target = output / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source / name, target)
    return output


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--shared', type=Path, required=True)
    args = parser.parse_args()
    print('Verified', len(verify_shared(args.shared.resolve())['workspace_shared']), 'accepted shared inputs')
