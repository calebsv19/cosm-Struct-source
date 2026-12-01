#!/usr/bin/env python3
"""Review a change of reference node for a single static world-coordinate wrench."""
import argparse
import json
import math
from pathlib import Path
import sys
import tempfile

from ss4.contracts import MAX_INPUT, Refusal, decode, digest, require
from ss4.native import NativeSession


def minus(a, b):
    return [x-y for x, y in zip(a, b)]


def plus(a, b):
    return [x+y for x, y in zip(a, b)]


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return [y*w-z*v, z*u-x*w, x*v-y*u]


def matches(actual, expected, floor):
    return len(actual) == len(expected) and all(
        math.isfinite(x) and math.isfinite(y) and abs(x-y) <= floor + 2e-7*max(abs(x), abs(y))
        for x, y in zip(actual, expected))


def load_model(path):
    with path.open('rb') as f:
        raw = f.read(MAX_INPUT+1)
    model = decode(raw)
    require(model['profile'] == 'frame_3d' and model['coordinate_system'] == 'right_handed_z_up_meters'
            and model['length_unit'] == 'm', 'Expected a spatial frame in world meters')
    require(len(model['supports']) == 1 and model['supports'][0]['dof_mask'] == 63,
            'Review requires one fully fixed support')
    require(model['gravity_m_s2'] == [0,0,0] and len(model['loads']) == 1,
            'Review requires zero gravity and one load')
    load = model['loads'][0]
    require(load['kind'] == 0 and load['local'] == 0 and len(load['values']) == 6,
            'Expected one world-coordinate nodal force and couple')
    nodes = {n['id']: n['xyz_m'] for n in model['nodes']}
    return raw, model, load, nodes


def solve(raw, native, support):
    with tempfile.TemporaryDirectory(prefix='wrench-reference-') as directory:
        root = Path(directory)
        (root/'model.json').write_bytes(raw)
        with NativeSession(native, root) as session:
            result = session.call('spatial_solve', dict(path='model.json', load_factor=1))
            identity = session.identity
    reaction = next(row['reaction'] for row in result['nodes'] if row['id'] == support)
    require(len(reaction) == 6, 'Expected six fixed-support reaction components')
    return reaction, identity


def review(original, candidate, native):
    raw_p, base, p, points = load_model(original)
    raw_q, changed, q, _ = load_model(candidate)
    require({k:v for k,v in base.items() if k!='loads'} == {k:v for k,v in changed.items() if k!='loads'},
            'Geometry, restraints, and other model data must match')
    require(p['id'] == q['id'] and p['target'] != q['target'], 'Select one load represented at two distinct named nodes')
    origin, reference = p['target'], q['target']
    force, couple = p['values'][:3], p['values'][3:]
    arm = minus(points[origin], points[reference])
    transport = cross(arm, force)
    expected = plus(couple, transport)
    support = base['supports'][0]['node']
    failures = []
    if force != q['values'][:3]:
        failures.append('loads[].values[0:3]: changing reference must preserve the world force')
    if not matches(q['values'][3:], expected, 2e-6):
        reverse = minus(couple, transport)
        reason = ('candidate matches the reversed moment arm' if matches(q['values'][3:], reverse, 2e-6)
                  else 'candidate differs from the transported moment')
        failures.append(f'load {q["id"]} at node {reference}, values[3:6]: {reason}; use (position[{origin}] - position[{reference}]) cross F')
    rows = []
    for label, raw, load in [('original',raw_p,p), ('candidate',raw_q,q)]:
        applied_force = load['values'][:3]
        about_support = plus(load['values'][3:], cross(minus(points[load['target']], points[support]), applied_force))
        equilibrium = [-x for x in applied_force + about_support]
        reaction, binary = solve(raw, native, support)
        if not (matches(reaction[:3], equilibrium[:3], 2e-5) and matches(reaction[3:], equilibrium[3:], 2e-6)):
            failures.append(f'{label}: native support reaction differs from independent static equilibrium')
        rows.append(dict(role=label, model_sha256=digest(raw), target=load['target'],
                         applied_force_n=applied_force, moment_at_target_nm=load['values'][3:],
                         equilibrium_reaction=equilibrium, native_reaction=reaction, native=binary))
    require(rows[0]['native'] == rows[1]['native'], 'Native identity changed between solves')
    a,b = [row['native_reaction'] for row in rows]
    if not (matches(a[:3], b[:3], 2e-5) and matches(a[3:], b[3:], 2e-6)):
        failures.append(f'Native reactions at fixed node {support} differ between representations')
    return dict(status='different' if failures else 'equivalent_at_support', load=p['id'], support=support,
                frame=base['coordinate_system'], original_point=origin, candidate_reference=reference,
                candidate_to_original_arm_m=arm, transport_moment_nm=transport,
                expected_candidate_moment_nm=expected, solves=rows, reaction_delta=minus(b,a), failures=failures)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('original','candidate','native'):
        parser.add_argument('--'+arg, required=True, type=Path)
    args = parser.parse_args()
    try:
        result = review(args.original, args.candidate, args.native)
        print(json.dumps(result, indent=2, allow_nan=False))
        return int(bool(result['failures']))
    except (Refusal, OSError, ValueError, KeyError, IndexError, TypeError, ArithmeticError, StopIteration) as error:
        print(json.dumps(dict(status='unavailable', message=str(error))), file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
