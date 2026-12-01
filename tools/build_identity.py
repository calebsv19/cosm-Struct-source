"""Record exact linked inputs and compiler identity; no Git HEAD-only claims."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
from compiler_identity import compiler_identity


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--compiler', required=True)
    parser.add_argument('--flags', required=True)
    parser.add_argument('--inputs', type=Path, nargs='+', required=True)
    parser.add_argument('--dependencies', type=Path, action='append', default=[])
    parser.add_argument('--mode', choices=['capture', 'finalize', 'verify', 'current'], required=True)
    args = parser.parse_args()
    record = {
        'schema': 'structural_sim_build_identity_v1',
        'compiler': args.compiler,
        'compiler_identity': compiler_identity(args.compiler),
        'compiler_version': subprocess.check_output([args.compiler, '--version'], text=True).strip(),
        'flags': args.flags,
        'integration_mode': 'workspace-linked-development',
        'inputs': {str(p.resolve()): digest(p) for p in args.inputs},
    }
    captured = args.output.with_suffix('.inputs.json')
    base_record = json.loads(json.dumps(record))
    if args.mode != 'capture':
        for dependency in args.dependencies:
            if dependency.exists():
                graph = json.loads(dependency.read_text())
                record['inputs'].update({str(Path(p).resolve()): digest(Path(p)) for p in graph['dependencies']})
    if args.mode == 'current':
        if not args.binary.exists() or not args.output.exists():
            raise SystemExit(1)
        record['binary_sha256'] = digest(args.binary)
        raise SystemExit(0 if json.loads(args.output.read_text()) == record else 1)
    if args.mode == 'capture':
        captured.write_text(json.dumps(record, indent=2, sort_keys=True) + '\n')
        return
    if args.mode == 'finalize':
        if json.loads(captured.read_text()) != base_record:
            raise SystemExit('Build input drift: discard this binary and rebuild from stable inputs')
        record['binary_sha256'] = digest(args.binary)
        captured.unlink()
    else:
        record['binary_sha256'] = digest(args.binary)
        if json.loads(args.output.read_text()) != record:
            raise SystemExit('Build identity mismatch: rebuild before reuse')
        return
    output = json.dumps(record, indent=2, sort_keys=True) + '\n'
    if not args.output.exists() or args.output.read_text() != output:
        temporary = args.output.with_suffix('.json.tmp')
        temporary.write_text(output)
        os.replace(temporary, args.output)


if __name__ == '__main__':
    main()
