"""Trace a framed COM offset through the drawer author and native support reactions."""
from copy import deepcopy
from pathlib import Path
import tempfile

from drawer.author import compile_assembly
from drawer.document import validate
from mounting.document import compile_model, cross, vector
from review_wrench_record import basis, project
from review_wrench_reference import matches, minus, plus
from ss4.contracts import MAX_INPUT, closed, decode, digest, encode, require
from ss4.native import NativeSession


def read_input(path):
    with path.open('rb') as stream:
        raw = stream.read(MAX_INPUT+1)
    return decode(raw), digest(raw)


def reactions(native, root, model, datum):
    raw = encode(model)
    (root/'model.json').write_bytes(raw)
    result = native.call('spatial_solve', dict(path='model.json', load_factor=1))
    return reaction_record(model, datum, result)


def reaction_record(model, datum, result):
    xyz = {n['id']: n['xyz_m'] for n in model['nodes']}
    fields = {n['id']: n['reaction'] for n in result['nodes']}
    total = [0.]*6
    support_rows = {}
    for support in model['supports']:
        node = support['node']
        wrench = fields[node]
        support_rows[node] = wrench
        about_datum = plus(wrench[3:],cross(minus(xyz[node],datum),wrench[:3]))
        total = plus(total,wrench[:3]+about_datum)
    return dict(model_sha256=digest(encode(model)), native_result_sha256=digest(encode(result)),
                support_reactions=support_rows, about_drawer_datum=total)


def observed_arm(obs):
    components = obs['components_m']
    vector(components)
    frame = obs.get('source_frame')
    rows = None
    if frame is not None:
        rows = basis(frame)
        require(frame['id']!='drawer','Source frame ID shadows the drawer frame')
    label = obs.get('components_frame')
    if label=='drawer':
        return list(components)
    elif frame is not None and label==frame['id']:
        return project(zip(*rows),components)
    return None


def trace(case, observation, binary):
    study, study_sha = read_input(case)
    validate(study)
    obs, obs_sha = read_input(observation)
    closed(obs,('schema','study_sha256','configuration','payload','components_m'),
           ('components_frame','source_frame'))
    require(obs['schema']=='drawer_com_observation_v1' and obs['study_sha256']==study_sha,
            'Observation must bind the exact authored study bytes')
    c = next((c for c in study['configurations'] if c['id']==obs['configuration']),None)
    payload = next((p for p in study['contents'] if p['id']==obs['payload']),None)
    require(c is not None and payload is not None,'Unknown drawer configuration or contents ID')
    components = obs['components_m']
    vector(components)
    out = dict(schema='drawer_load_trace_v1',study_sha256=study_sha, observation_sha256=obs_sha,
               configuration=c['id'], authored_payload=deepcopy(payload), observation=obs,
               reference_node='drawer', application_point='contents center of mass',
               first_difference=None)
    arm = observed_arm(obs)
    if arm is None:
        return dict(out,status='unknown',stage='components_to_drawer_offset',
                    reason='No resolved basis for the source components',
                    compiled_load=None,support_contribution=None),2
    # In the drawer schema the datum axes are world-aligned; components are offsets.
    expected_arm = payload['com_m']
    force = [payload['mass_kg']*a for a in study['acceleration_m_s2']]
    expected = force+cross(expected_arm,force)
    out['conversion'] = dict(stage='components_to_drawer_offset', frame_used=obs.get('components_frame'),
                             expected_m=expected_arm,actual_m=arm)
    # Feed the converted observation through the normal authoring and mounting compilers.
    payload['com_m'] = arm
    assembly = compile_assembly(study,c)
    model = compile_model(assembly)
    load = next(x for x in model['loads'] if x['id']=='payload_'+payload['id'])
    datum = next(n['xyz_m'] for n in model['nodes'] if n['id']==load['target'])
    unloaded = dict(model,loads=[x for x in model['loads'] if x['id']!=load['id']])
    with tempfile.TemporaryDirectory(prefix='drawer-load-trace-') as temp:
        root = Path(temp)
        with NativeSession(binary,root) as native:
            full = reactions(native,root,model,datum)
            background = reactions(native,root,unloaded,datum)
            identity = native.identity
    contribution = minus(full['about_drawer_datum'],background['about_drawer_datum'])
    expected_reaction = [-x for x in expected]
    def agrees(a,b):
        return matches(a[:3],b[:3],2e-5) and matches(a[3:],b[3:],2e-6)
    gates = dict(components_to_drawer_offset=matches(arm,expected_arm,1e-10),
                 compiled_nodal_wrench=agrees(load['values'],expected),
                 native_support_contribution=agrees(contribution,expected_reaction))
    first = next((stage for stage, passed in gates.items() if not passed),None)
    out.update(status='different' if first else 'agrees',first_difference=first,gates=gates,
               assembly_sha256=digest(encode(assembly)), compiled_load=load,expected_load=expected,
               drawer_datum_world_m=datum,actual_com_world_m=plus(datum,arm),
               full=full,background=background,native=identity,
               support_contribution=contribution,expected_support_contribution=expected_reaction,
               reaction_error=minus(contribution,expected_reaction))
    return out,int(first is not None)
