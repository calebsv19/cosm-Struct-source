#!/usr/bin/env python3
"""Trace a mapped member in a sealed prescribed-temperature Structural assembly."""
import argparse
import hashlib
from fractions import Fraction
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from ss4.contracts import MAX_INPUT, MAX_RESULT, Refusal, decode, digest, identifier
from ss4.storage import Workspace
from ss9.assembly_reader import read as read_assembly


class TraceInputs:
    """Retain the exact bytes consumed by the owner reader for field diagnostics."""

    def __init__(self, workspace):
        self.workspace = workspace
        self.files = {}
        self.hashes = {}

    def read(self, path, limit=MAX_INPUT):
        name = path.rsplit('/', 1)[-1]
        try:
            raw = self.workspace.read(path, limit)
        except Refusal as error:
            raise Refusal(error.status, f'{name}: {error}') from error
        if name == 'receipt.json':
            self.hashes = decode(raw)['files']
        elif name in self.hashes:
            actual = digest(raw)
            if actual != self.hashes[name]:
                raise Refusal('stale_input', f'{name}: expected SHA256 {self.hashes[name]}, found {actual}')
        elif name == 'READY' and raw != (digest(self.files['receipt.json']) + '\n').encode():
            raise Refusal('stale_input', 'READY does not identify the current receipt.json')
        self.files[name] = raw
        return raw

    def document(self, name):
        return decode(self.files[name], MAX_RESULT)


def select(rows, key, value):
    for row in rows:
        if row[key] == value:
            return row
    raise Refusal('not_found', f'No {key}={value} in the selected assembly')


def compare(site, actual, origin, expected):
    if actual != expected:
        raise Refusal('connection_mismatch', f'{site} = {actual}; {origin} requires {expected}')


def trace(inputs, member, time):
    request = inputs.document('request.json')
    try:
        index = next(i for i, t in enumerate(request['times'])
                     if Fraction(t['time_num'], t['time_den']) == time)
    except StopIteration:
        raise Refusal('not_found', f'No stored case at {time} s') from None
    mapping = select(inputs.document('map.json'), 'member', member)
    rule = select(request['members'], 'member', mapping['parent_member'])
    layer = select(rule['layers'], 'layer_id', mapping['layer_id'])
    source = rule['source']
    compare('map.json source_id', mapping['source_id'], 'request.json member source', source)
    srcfile = f'source-{source}.json'
    data = inputs.document(srcfile)['payload']['trace']
    step = Fraction(data['scenario']['step_num'], data['scenario']['step_den'])
    sample = time / step
    if sample.denominator != 1 or not 0 <= sample < len(data['samples']):
        raise Refusal('connection_mismatch', f'{srcfile}: no exact sample at {time} s')
    sample = int(sample)
    resultfile = f'case-{index}.json'
    sidefile = f'case-{index}-thermal.json'
    snap = inputs.document(resultfile)
    for site, rows in [('times.json', inputs.document('times.json')[index]['sources']),
                       ('receipt.json', inputs.document('receipt.json')['cases'][index]['sources']),
                       (resultfile, snap['sources'])]:
        compare(f'{site} {source}.sample', select(rows, 'source_id', source)['sample'],
                f'{time} s / {step} s per sample in {srcfile}', sample)
    cell = mapping['source_cell_index']
    cell_id = data['spatial']['cells'][cell]['cell_id']
    compare('map.json cell ID', mapping['source_cell_id'], srcfile, cell_id)
    raw = data['samples'][sample][cell]
    temperature = float.fromhex(raw)
    mapped = select(inputs.document(sidefile)['members'], 'member', member)
    result = select(snap['result']['members'], 'id', member)
    for site, row in [('map.json', mapping), (sidefile, mapped), (resultfile, result)]:
        for field in ('stress_free_temperature_k', 'expansion_per_k'):
            if site == resultfile and math.isclose(row[field], layer[field], rel_tol=2e-15):
                continue
            compare(f'{site} {member}.{field}', row[field],
                    f"request.json member {rule['member']} layer {layer['layer_id']}.{field}", layer[field])
        if site != 'map.json':
            # Native output is serialized in decimal by cJSON.
            if site == sidefile or not math.isclose(row['temperature_k'], temperature, rel_tol=2e-15):
                compare(f'{site} {member}.temperature_k', row['temperature_k'],
                        f'{srcfile} samples[{sample}][{cell}]', temperature)
    strain = layer['expansion_per_k'] * (temperature - layer['stress_free_temperature_k'])
    if not math.isclose(result['thermal_strain'], strain, rel_tol=2e-14, abs_tol=0):
        raise Refusal('connection_mismatch', f"{resultfile} thermal_strain={result['thermal_strain']}; alpha*(T-Tref) requires {strain}")
    u = result['local_displacement']
    return dict(request=request['request_id'], time_seconds=str(time), case_index=index,
                member=member, parent=rule['member'], layer=layer['layer_id'],
                source_id=source, source=srcfile, source_sha256=inputs.hashes[srcfile], source_cell=cell_id,
                cell_index=cell, sample=sample, raw_kelvin_hex=raw, temperature_k=temperature,
                authored_reference_k=layer['stress_free_temperature_k'], alpha_per_k=layer['expansion_per_k'],
                mapping_file=sidefile, expression='sf_th_eigenstrain: alpha * (T - Tref)',
                expected_strain=strain, recorded_strain=result['thermal_strain'], result_file=resultfile,
                length_m=result['length_m'], free_expansion_m=result['length_m'] * strain,
                recorded_local_axial_displacement_m=u[6]-u[0])


def verified_trace(inputs, request, member, time):
    try:
        read_assembly(inputs, request)
    except Refusal as error:
        # Localize a regenerated field mismatch using the already-read, hash-verified bytes.
        # The authoritative reader refusal still wins if the selected fields agree.
        if error.message in ('Saved assembly regeneration differs', 'Saved exact time/source indices differ',
                             'Saved snapshot binding differs'):
            trace(inputs, member, time)
        raise
    return trace(inputs, member, time)


def check_helper(args):
    if not args.fisics:
        return 'unverified (no compiler selected)'
    core = args.structural_core.resolve()
    with tempfile.TemporaryDirectory(prefix='thermal-trace-') as tmp:
        out = Path(tmp) / 'report.json'
        cmd = [args.fisics.resolve(), '--overlay=physics-semantics', '-DCORE_STRUCTURAL_PHYSICAL_SEMANTICS=1',
               *['-I'+str(p) for p in (args.fisics_include.resolve(), core/'include', core/'src',
                                        core.parent/'core_base/include')],
               '--physical-semantics-policy', core/'physics/frame_policy.json',
               '--physical-semantics-function', 'sf_th_eigenstrain', '--physical-semantics-strict',
               '--emit-physical-semantics-json', out, core/'src/core_structural_thermal_strain.c']
        env = dict(os.environ, TMPDIR=tmp, FISICS_MAX_PROCS='1')
        for key in ('CPATH','C_INCLUDE_PATH','FISICS_OVERLAY','DISABLE_CODEGEN'):
            env.pop(key,None)
        result = subprocess.run(cmd, cwd=tmp, env=env, capture_output=True, text=True, timeout=60)
        if result.returncode:
            raise Refusal('helper_check_failed', (result.stdout+result.stderr)[-1600:])
        report = json.loads(out.read_bytes())
        s = report['selection']
        if not (report['analysis_valid'] and s['enumeration_complete'] and s['accepted']
                and s['checked'] == s['required'] > 0 and not s['permitted_trust'] and not s['blocked']):
            raise Refusal('helper_check_failed', str(s))
        return dict(scope='current source', source=str(cmd[-1]), checked=s['checked'], required=s['required'],
                    compiler_sha256=digest(cmd[0].read_bytes()), report_sha256=digest(out.read_bytes()))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('workspace', 'request', 'member', 'time'):
        p.add_argument('--'+name, required=True)
    for name in ('fisics','fisics-include','structural-core'):
        p.add_argument('--'+name, type=Path)
    p.add_argument('--current-source', type=Path, help='Compare this producer export to the sealed source')
    args = p.parse_args()
    if len({bool(x) for x in (args.fisics, args.fisics_include, args.structural_core)}) != 1:
        p.error('select --fisics, --fisics-include and --structural-core together')
    try:
        identifier(args.request)
        time = Fraction(args.time)
        inputs = TraceInputs(Workspace(args.workspace))
        output = verified_trace(inputs, args.request, args.member, time)
        if args.current_source:
            # Compare the explicitly supplied producer export with the sealed input.
            with args.current_source.open('rb') as stream:
                hasher = hashlib.sha256()
                for block in iter(lambda: stream.read(65536), b''):
                    hasher.update(block)
                actual = hasher.hexdigest()
            if actual != output['source_sha256']:
                raise Refusal('stale_input', f"{args.current_source} SHA256 {actual} differs from {output['source']} {output['source_sha256']}")
            output['current_source_verified'] = str(args.current_source)
        output['helper_check'] = check_helper(args)
        print(json.dumps(output, indent=2, allow_nan=False))
        return 0
    except Refusal as error:
        print(json.dumps(error.json()), file=sys.stderr)
    except (ArithmeticError, ValueError, KeyError, IndexError, TypeError, OSError, subprocess.TimeoutExpired) as error:
        print(json.dumps(dict(status='trace_unavailable', message=str(error))), file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
