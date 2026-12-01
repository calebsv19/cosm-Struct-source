#!/usr/bin/env python3
"""Explicit standalone mounting CLI; no installed app or default solver changes."""
import argparse
import json
from pathlib import Path
import shutil
import tempfile
from mounting.document import compile_model
from mounting.compare import compare
from mounting.report import markdown, summarize
from ss4.bundle import publish_bundle
from ss4.contracts import Refusal, decode, digest, encode, require
from ss4.native import NativeSession, identity


def run(case, binary, output, contact_binary=None):
    case = Path(case).resolve(strict=True)
    original = case.read_bytes(); d = decode(original); model = compile_model(d)
    if 'contact_history' in d:
        from mounting.contact_run import run_contact
        require(contact_binary is not None, 'Compression-only histories require --contact-binary from make contact-build', 'unsupported')
        return run_contact(case, binary, contact_binary, output)
    output = Path(output).absolute()
    require(not output.exists() and output.parent.is_dir(), 'Output must be fresh with an existing parent', 'conflict')
    stage = Path(tempfile.mkdtemp(prefix='.mounting-', dir=output.parent))
    try:
        (stage/'assembly.json').write_bytes(original)
        (stage/'model.json').write_bytes(encode(model))
        with NativeSession(binary, stage) as native:
            raw = native.solve(stage/'model.json')
            native_identity = native.identity
        require(native.p.returncode == 0, 'Native exited unsuccessfully after response', 'worker_failure')
        require(identity(binary) == native_identity, 'Native identity changed during solve', 'identity_mismatch')
        result = summarize(d, model, raw)
        result['identity'] = dict(assembly_sha256=digest(original), model_sha256=digest(encode(model)),
                                  native=native_identity, native_result_sha256=digest(encode(raw)),
                                  adapter_inputs={str(p.resolve()): digest(p.read_bytes()) for p in
                                                  [Path(__file__), *sorted((Path(__file__).parent/'mounting').glob('*.py')),
                                                   Path(__file__).parent/'ss4/native.py', Path(__file__).parent/'ss4/contracts.py']})
        (stage/'native_result.json').write_bytes(encode(raw))
        (stage/'result.json').write_bytes(encode(result))
        (stage/'REPORT.md').write_text(markdown(result))
        manifest = {p.name: digest(p.read_bytes()) for p in sorted(stage.iterdir()) if p.is_file()}
        (stage/'manifest.json').write_bytes(encode(dict(schema='structural_sim_mounting_bundle_v1', files=manifest)))
        require(not output.exists(), 'Output appeared during solve', 'conflict')
        publish_bundle(stage, output)
        return result
    finally:
        if stage.exists():
            shutil.rmtree(stage)


def read(output):
    output = Path(output)
    manifest = decode((output/'manifest.json').read_bytes())
    files={'assembly.json','model.json','native_result.json','result.json','REPORT.md'}
    if manifest.get('schema') == 'structural_sim_mounting_contact_bundle_v1':
        files |= {'contact_request.json','contact_history.json','reconstruction_models.json'}
    require(manifest.get('schema') in ('structural_sim_mounting_bundle_v1','structural_sim_mounting_contact_bundle_v1') and
            set(manifest.get('files', {})) == files,
            'Invalid mounting manifest', 'invalid_result')
    for name, sha in manifest['files'].items():
        require(digest((output/name).read_bytes()) == sha, 'Mounting bundle digest mismatch: ' + name, 'identity_mismatch')
    result = decode((output/'result.json').read_bytes(), 32*1024*1024)
    identity = result['identity']
    for name, key in [('assembly.json','assembly_sha256'), ('model.json','model_sha256'), ('native_result.json','native_result_sha256')]:
        require(digest((output/name).read_bytes()) == identity[key], 'Mounting result identity mismatch', 'identity_mismatch')
    require(encode(compile_model(decode((output/'assembly.json').read_bytes()))) == (output/'model.json').read_bytes(),
            'Assembly/model mismatch', 'identity_mismatch')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    commands = p.add_subparsers(dest='command', required=True)
    v = commands.add_parser('validate'); v.add_argument('case', type=Path)
    r = commands.add_parser('run'); r.add_argument('case', type=Path); r.add_argument('--binary', type=Path, required=True); r.add_argument('--output', type=Path, required=True)
    r.add_argument('--contact-binary', type=Path)
    r = commands.add_parser('read'); r.add_argument('output', type=Path)
    r = commands.add_parser('compare'); r.add_argument('baseline', type=Path); r.add_argument('candidate', type=Path)
    a = p.parse_args()
    try:
        if a.command == 'validate':
            m = compile_model(decode(a.case.read_bytes()))
            result = dict(status='valid_assembly_description', native_admission='not_run', compiled_nodes=len(m['nodes']))
        elif a.command == 'run':
            result = run(a.case, a.binary, a.output, a.contact_binary)
        elif a.command == 'read':
            result = read(a.output)
        else:
            result = compare(read(a.baseline), read(a.candidate),
                             decode((a.baseline/'assembly.json').read_bytes()), decode((a.candidate/'assembly.json').read_bytes()))
        print(json.dumps(result, allow_nan=False)); return 0
    except Refusal as e:
        print(json.dumps(dict(ok=False, error=e.json()))); return 2
    except (OSError, ValueError, KeyError, TypeError) as e:
        print(json.dumps(dict(ok=False, error=dict(status='invalid_document_or_io', message=str(e))))); return 2


if __name__ == '__main__':
    raise SystemExit(main())
