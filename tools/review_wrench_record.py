#!/usr/bin/env python3
"""Bind two nodal wrench models and review a passive rotation and reference shift."""
import argparse
import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

from review_wrench_reference import cross, load_model, matches, minus, plus, review, solve
from ss4.contracts import MAX_INPUT, Refusal, closed, decode, digest, encode, identifier, require

SCHEMA = 'structural_wrench_review_v1'
WORLD = 'right_handed_z_up_meters'


def read_json(path):
    with path.open('rb') as stream:
        return decode(stream.read(MAX_INPUT+1))


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def project(rows, vec):
    return [dot(row, vec) for row in rows]


def basis(frame):
    closed(frame, ('id', 'axes_in_world'))
    identifier(frame['id'])
    require(frame['id'] != WORLD, 'Use a separate review-frame ID')
    rows = frame['axes_in_world']
    require(isinstance(rows, list) and len(rows) == 3 and
            all(isinstance(row, list) and len(row) == 3 and
                all(type(x) in (float,int) and math.isfinite(x) for x in row) for row in rows),
            'Expected three finite review axes in world coordinates')
    for i in range(3):
        for j in range(3):
            require(abs(dot(rows[i],rows[j]) - int(i==j)) <= 1e-12, 'Review axes must be orthonormal')
    require(abs(dot(cross(rows[0],rows[1]),rows[2])-1) <= 1e-12, 'Review axes must be right-handed')
    return rows


def create(args):
    frame = read_json(args.frame)
    basis(frame)
    record = dict(schema=SCHEMA, world=WORLD, frame=frame)
    for role, path in [('original',args.original),('candidate',args.candidate)]:
        require(not path.is_symlink() and path.resolve().parent == args.record.resolve().parent,
                'Put the record and both linked model files in the same directory')
        raw, _, load, _ = load_model(path)
        record[role] = dict(file=path.name, sha256=digest(raw), load_id=load['id'])
        record['application_point' if role=='original' else 'moment_reference'] = load['target']
    require(record['application_point'] != record['moment_reference'] and
            record['original']['load_id'] == record['candidate']['load_id'], 'Expected one load at two distinct points')
    with args.record.open('xb') as stream:
        stream.write(encode(record))
    return record, 0


def bound_model(directory, entry, role, node):
    closed(entry, ('file','sha256','load_id'))
    name = entry['file']
    require(isinstance(name,str) and name not in ('','.','..') and Path(name).name == name,
            f'{role}: expected sibling model filename')
    path = directory/name
    require(not path.is_symlink(), f'{role}: linked model is a symlink')
    # Hash and interpret the same bytes before passing them to a native session.
    with path.open('rb') as stream:
        raw = stream.read(MAX_INPUT+1)
    require(len(raw)<=MAX_INPUT and digest(raw)==entry['sha256'], f'{role}: stale model bytes in {name}')
    model = decode(raw)
    loads = model['loads']
    require(len(loads)==1 and loads[0]['id']==entry['load_id'], f'{role}: load ID mismatch in {name}')
    require(loads[0]['target']==node, f"{role}: recorded point {node} differs from {name} load target {loads[0]['target']}")
    return raw,model


def check(args):
    with args.record.open('rb') as stream:
        record_bytes = stream.read(MAX_INPUT+1)
    rec = decode(record_bytes)
    closed(rec, ('schema','world','frame','original','candidate','application_point','moment_reference'))
    require(rec['schema']==SCHEMA and rec['world']==WORLD, 'Unknown record schema or world frame')
    rows = basis(rec['frame'])
    rp, _ = bound_model(args.record.parent,rec['original'],'original',rec['application_point'])
    rq, model = bound_model(args.record.parent,rec['candidate'],'candidate',rec['moment_reference'])
    with tempfile.TemporaryDirectory(prefix='bound-wrench-') as folder:
        p,q = Path(folder)/'original.json',Path(folder)/'candidate.json'
        p.write_bytes(rp)
        q.write_bytes(rq)
        base = review(p,q,args.native)
    original, candidate = base['solves']
    arm = base['candidate_to_original_arm_m']
    force = original['applied_force_n']
    moment = original['moment_at_target_nm']
    local_force = project(rows,force)
    local_moment = project(rows,moment)
    local_arm = project(rows,arm)
    paths = {'shift_then_rotate': project(rows,plus(moment,cross(arm,force))),
             'rotate_then_shift': plus(local_moment,cross(local_arm,local_force))}
    failures = list(base['failures'])
    if not matches(*paths.values(),2e-6):
        failures.append('Shift and rotation disagree in the review frame')
    wrong_world = project(zip(*rows),plus(local_moment,cross(arm,local_force)))
    if (not matches(candidate['moment_at_target_nm'],base['expected_candidate_moment_nm'],2e-6)
            and matches(candidate['moment_at_target_nm'],wrong_world,2e-6)):
        failures.append('Candidate couple matches using the world arm as review-frame components')
    routes = {}
    for order, local_q in paths.items():
        # The native nodal codec is world-only. Re-express each result for its own solve.
        world_q = project(zip(*rows),local_q)
        world_force = project(zip(*rows),local_force)
        computed = copy.deepcopy(model)
        computed['loads'][0]['values'] = world_force + world_q
        raw = encode(computed)
        reaction, identity = solve(raw,args.native,base['support'])
        require(identity==original['native'], 'Native identity changed during route verification')
        for row in (original,candidate):
            other = row['native_reaction']
            if not (matches(reaction[:3],other[:3],2e-5) and matches(reaction[3:],other[3:],2e-6)):
                failures.append(f"{order}: support reaction differs from {row['role']}")
        routes[order] = dict(review_moment_nm=local_q,world_moment_nm=world_q,world_force_n=world_force,
                             model_sha256=digest(raw),world_support_reaction=reaction)
    result = dict(status='different' if failures else 'equivalent_at_support', record=rec,
                world_arm_m=arm, review_arm_m=local_arm, review_force_n=local_force,
                native_comparison=base, routes=routes, failures=failures)
    if args.command=='witness':
        from wrench_witness import export
        result['native_status'] = result['status']
        try:
            static = export(result,digest(record_bytes),args.compiler,args.include,args.out)
        except (OSError,ValueError,Refusal,subprocess.SubprocessError,KeyError) as error:
            result.update(status='unavailable', static=dict(status='unavailable', message=str(error)))
            return result, 2
        result['static'] = static
        if static['status']=='rejected':
            result['status'] = 'rejected'
            return result, 1
    return result, int(bool(failures))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    for name, flags in [('create',('original','candidate','frame','record')), ('check',('record','native')),
                        ('witness',('record','native','compiler','include','out'))]:
        sub = commands.add_parser(name)
        for flag in flags:
            sub.add_argument('--'+flag,type=Path,required=True)
    args = parser.parse_args()
    try:
        result,code = (create if args.command=='create' else check)(args)
        print(json.dumps(result, indent=2, allow_nan=False))
        return code
    except (Refusal,OSError,ValueError,KeyError,IndexError,TypeError,ArithmeticError,StopIteration) as error:
        print(json.dumps(dict(status='unavailable',message=str(error))),file=sys.stderr)
        return 2


if __name__=='__main__':
    sys.exit(main())
