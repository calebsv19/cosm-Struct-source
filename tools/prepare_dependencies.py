"""Verify Struct's declared dependency files and materialize its public inputs."""

import argparse
import hashlib
import json
import shutil
from pathlib import Path, PurePosixPath
import tarfile
import tempfile

SOURCE = Path(__file__).resolve().parents[1]
METADATA = json.loads((SOURCE / 'SOURCE.json').read_text())
SHARED_OVERLAY = SOURCE / 'third_party/shared-overlay'
PUBLIC_INPUTS = {'headless': 'shared', 'viewer': 'gui-inputs'}


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def verify_files(root, expected):
    paths = {}
    for path in root.rglob('*'):
        if path.is_symlink() or not (path.is_dir() or path.is_file()):
            raise ValueError(f'Unexpected dependency entry: {path}')
        if path.is_file():
            paths[path.relative_to(root).as_posix()] = sha256(path.read_bytes())
    if paths != expected:
        differences = sorted(name for name in paths.keys() | expected.keys()
                             if paths.get(name) != expected.get(name))
        raise ValueError(f'Dependency files differ in {root}: {", ".join(differences[:8])}')


def overlay_files():
    manifest_bytes = (SHARED_OVERLAY / 'MANIFEST.json').read_bytes()
    manifest_digest = METADATA['shared_overlay_manifest_sha256']
    if sha256(manifest_bytes) != manifest_digest:
        raise ValueError('The shared-overlay manifest differs from SOURCE.json')
    manifest = json.loads(manifest_bytes)
    verify_files(SHARED_OVERLAY, {**manifest['files'], **manifest['legal_files'],
                                 'MANIFEST.json': manifest_digest})
    return manifest['files']


def install_overlay(root, files):
    for name in files:
        target = root / name
        target.parent.mkdir(parents=True, exist_ok=True)
        if target.exists():
            raise ValueError(f'Overlay duplicates a public input: {name}')
        shutil.copy2(SHARED_OVERLAY / name, target)


def materialize(archive, output, metadata):
    expected = metadata['files']
    seen = set()
    with tarfile.open(archive, mode='r|gz') as source:
        for member in source:
            prefix, _, name = member.name.partition('/')
            if name not in expected:
                continue
            if not prefix.endswith('-' + metadata['commit']) or name in seen or not member.isfile():
                raise ValueError(f'Unexpected pinned archive entry: {member.name}')
            if PurePosixPath(name).is_absolute() or '..' in PurePosixPath(name).parts:
                raise ValueError(f'Invalid dependency path: {name}')
            with source.extractfile(member) as stream:
                data = stream.read()
            if sha256(data) != expected[name]:
                raise ValueError(f'Dependency digest mismatch: {name}')
            target = output / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
            target.chmod(0o755 if member.mode & 0o111 else 0o644)
            seen.add(name)
    if seen != expected.keys():
        raise ValueError(f'Missing pinned files: {", ".join(sorted(expected.keys() - seen)[:8])}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--headless', type=Path, required=True)
    parser.add_argument('--viewer', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.absolute()
    try:
        approved = overlay_files()
        if output.exists() or output.is_symlink() or output != output.resolve():
            raise ValueError('Choose a new physical dependency directory')
        output.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='.struct-deps-', dir=output.parent) as temporary:
            staging = Path(temporary) / 'inputs'
            for name, folder in PUBLIC_INPUTS.items():
                materialize(getattr(args, name), staging / folder, METADATA['dependencies'][name])
            shared = staging / 'shared'
            install_overlay(shared, approved)
            verify_files(shared, {**METADATA['dependencies']['headless']['files'], **approved})
            gui = staging / 'gui-inputs'
            commit_marker = (METADATA['dependencies']['viewer']['commit'] + '\n').encode()
            (gui / 'accepted_shared_commit').write_bytes(commit_marker)
            verify_files(gui, {**METADATA['dependencies']['viewer']['files'],
                               'accepted_shared_commit': sha256(commit_marker)})
            staging.rename(output)
    except (OSError, ValueError, tarfile.TarError) as error:
        parser.exit(1, f'Struct dependency verification failed: {error}\n')


if __name__ == '__main__':
    main()
