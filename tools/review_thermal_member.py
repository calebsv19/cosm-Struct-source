#!/usr/bin/env python3
"""Compare the same mapped member at an exact stored time in two sealed assemblies."""
import argparse
from fractions import Fraction
import json
import math
from pathlib import Path
import sys

from trace_thermal_member import TraceInputs, Workspace, Refusal, identifier, select, verified_trace


def displacement_bound(a, b):
    return 2e-11 + 2e-7 * max(abs(a), abs(b))


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def observe(workspace, request, member, time, load_id):
    identifier(request)
    inputs = TraceInputs(Workspace(workspace))
    data = verified_trace(inputs, request, member, time)
    model = inputs.document('model.json')
    element = select(model['members'], 'id', member)
    result = inputs.document(data['result_file'])['result']
    ends = [element['node_a'], element['node_b']]
    pos = [select(model['nodes'], 'id', node)['xyz_m'] for node in ends]
    u = [select(result['nodes'], 'id', node)['displacement'][:3] for node in ends]
    length = math.dist(*pos)
    axis = [(b-a)/length for a, b in zip(*pos)]
    relative = [b-a for a, b in zip(*u)]
    axial = dot(axis, relative)
    recorded = data['recorded_local_axial_displacement_m']
    if abs(axial-recorded) > displacement_bound(axial, recorded):
        raise Refusal('frame_mismatch', f"{data['result_file']} world endpoint displacements project to {axial} m along {ends}; member local record gives {recorded} m")
    data.update(nodes=ends, positions_m=pos, positive_local_x_world=axis, world_delta_m=relative,
                projected_axial_m=axial, template_sha256=inputs.hashes['template.json'],
                native=inputs.document('receipt.json')['native'],
                load_factor=inputs.document('request.json')['load_factor'])
    if not math.isfinite(axial) or not math.isfinite(recorded):
        raise Refusal('frame_mismatch', 'Nonfinite axial displacement')
    if load_id:
        load = select(model['loads'], 'id', load_id)
        if load['kind'] != 0 or load.get('local', 0) != 0:
            raise Refusal('unsupported', 'Expected a world-coordinate nodal load in model.json')
        force = load['values'][:3]
        axial_force = dot(force, axis)
        transverse = math.dist(force, [axial_force*x for x in axis])
        data['force'] = dict(id=load_id, node=load['target'], world_n=force, magnitude_n=math.hypot(*force),
                             projection_on_member_n=axial_force, transverse_n=transverse)
    return data, model


def compare(args):
    runs = []
    for label in ('baseline','candidate'):
        try:
            runs.append(observe(getattr(args,label), getattr(args,label+'_request'),
                                args.member, Fraction(args.time), args.expect_axial_load))
        except Refusal as error:
            raise Refusal(error.status, f'{label}: {error}') from error
    (a, ma), (b, mb) = runs
    # Topology and world geometry must correspond before subtracting displacements.
    for key in ('parent','layer','source_id','source_cell','cell_index','nodes','positions_m'):
        if a[key] != b[key]:
            raise Refusal('incomparable', f'{key} differs: {a[key]} versus {b[key]}')
    def topology(model):
        return sorted((e['id'], e['node_a'], e['node_b']) for e in model['members'])

    if topology(ma) != topology(mb):
        raise Refusal('incomparable', 'model.json member connectivity changed')
    changes = []
    def record(site, key, left, right):
        if left != right:
            changes.append(dict(site=site, field=key, baseline=left, candidate=right))
    for site, keys in [('producer', ('source_sha256','sample','temperature_k')),
                       ('authored mapping', ('authored_reference_k','alpha_per_k','load_factor'))]:
        for key in keys:
            record(site,key,a[key],b[key])
    for key in sorted(set(ma) | set(mb)):
        if ma.get(key) != mb.get(key):
            changes.append(dict(site='derived model.json', field=key))
    for key in ('expected_strain','recorded_strain','free_expansion_m','recorded_local_axial_displacement_m'):
        record('member response',key,a[key],b[key])
    predicted = b['free_expansion_m']-a['free_expansion_m']
    observed = b['projected_axial_m']-a['projected_axial_m']
    bound = displacement_bound(predicted, observed)
    failures = []
    if args.expect_free_delta and abs(observed-predicted) > bound:
        failures.append('Projected displacement change exceeds the selected free-expansion delta bound')
    if args.expect_axial_load:
        if a['force']['node'] != b['force']['node']:
            raise Refusal('incomparable', 'Selected nodal load target changed')
        for label, side in [('baseline',a),('candidate',b)]:
            f = side['force']
            if not f['magnitude_n'] or f['transverse_n'] > 1e-10*f['magnitude_n']:
                failures.append(f"{label}: model.json load {f['id']} at {f['node']} has {f['transverse_n']} N transverse to member local x")
    return dict(status='expectation_failed' if failures else 'compared',
                first_selected_difference=changes[0] if changes else None, changes=changes,
                baseline=a, candidate=b, predicted_free_delta_m=predicted, observed_axial_delta_m=observed,
                free_delta_test=dict(requested=args.expect_free_delta, tolerance_m=bound),
                expected_axial_load=args.expect_axial_load, failures=failures)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for label in ('baseline','candidate'):
        p.add_argument('--'+label, type=Path, required=True)
        p.add_argument('--'+label+'-request', required=True)
    p.add_argument('--member', required=True)
    p.add_argument('--time', required=True)
    p.add_argument('--expect-free-delta', action='store_true')
    p.add_argument('--expect-axial-load', metavar='NODAL_LOAD_ID')
    try:
        output = compare(p.parse_args())
        print(json.dumps(output, indent=2, allow_nan=False))
        return 1 if output['failures'] else 0
    except Refusal as error:
        print(json.dumps(error.json()),file=sys.stderr)
    except (ArithmeticError, KeyError, ValueError, TypeError, OSError, IndexError) as error:
        print(json.dumps(dict(status='review_unavailable', message=str(error))),file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
