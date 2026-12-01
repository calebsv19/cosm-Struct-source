"""Compiler-observed GUI dependencies and executable identity."""
import hashlib
import json
from pathlib import Path
import shlex
from compiler_identity import compiler_identity


def observe(depfile):
    line = Path(depfile).read_text().replace('\\\n', ' ').splitlines()[0]
    return [Path(name).resolve() for name in shlex.split(line.split(':', 1)[1])]


def record(inputs, files):
    for path in files:
        key = str(path.resolve())
        # Preserve first-observed bytes; the final readback checks drift once.
        # Repeated SDK headers must not replace earlier translation-unit identity.
        if key not in inputs:
            inputs[key] = hashlib.sha256(path.read_bytes()).hexdigest()


def shared_dependencies(vulkan):
    files = set()
    for path in vulkan.rglob('*.deps/*.json'):
        files.update(Path(name) for name in json.loads(path.read_text())['dependencies'])
    return sorted(files)
