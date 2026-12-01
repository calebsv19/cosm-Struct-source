"""Bind framed observations at entry and replay their incremental support wrenches."""
from pathlib import Path
import tempfile

from mounting.document import cross
from review_wrench_reference import matches, minus
from ss4.contracts import HASH, closed, decode, digest, encode, require
from ss4.native import NativeSession
from .load_trace import observed_arm, reaction_record


def study_binding(d):
    return digest(encode({k:v for k,v in d.items() if k!='load_entries'}))


def enter(d, study_sha, payload_id, observation_raw):
    obs = decode(observation_raw)
    require(isinstance(obs,dict) and obs.get('study_sha256')==study_sha,'Observation must bind the exact study supplied at load entry')
    entry = dict(payload=payload_id, study_binding=study_binding(d),
                 observation_text=observation_raw.decode(), observation_sha256=digest(observation_raw))
    d.setdefault('load_entries',[]).append(entry)
    validate_entries(d)


def validate_entries(d):
    entries = d['load_entries']
    require(isinstance(entries,list) and 0<len(entries)<=256,'Invalid load entry count')
    base = study_binding(d)
    unique = set()
    payloads = {p['id']:p for p in d['contents']}
    configs = {c['id'] for c in d['configurations']}
    for entry in entries:
        closed(entry,('payload','study_binding','observation_text','observation_sha256'))
        require(entry['study_binding']==base,'Authored study changed since load entry')
        require(isinstance(entry['observation_text'],str),'Invalid source observation')
        raw = entry['observation_text'].encode()
        require(digest(raw)==entry['observation_sha256'],'Source observation bytes changed')
        obs = decode(raw)
        closed(obs,('schema','study_sha256','configuration','payload','components_m'),('components_frame','source_frame'))
        require(obs['schema']=='drawer_com_observation_v1' and isinstance(obs['study_sha256'],str)
                and HASH.fullmatch(obs['study_sha256']), 'Invalid source observation schema or study digest')
        pid = entry['payload']
        require(pid in payloads and obs['payload']==pid,'Source observation belongs to a different payload')
        key = (obs['configuration'],pid)
        require(key[0] in configs and key not in unique,'Unknown configuration or duplicate load entry')
        unique.add(key)
        arm = observed_arm(obs)
        require(arm is not None and matches(arm,payloads[pid]['com_m'],1e-10),
                'Source frame conversion does not reproduce the authored COM offset')


def solve(model,binary,expected_identity):
    with tempfile.TemporaryDirectory(prefix='drawer-source-replay-') as td:
        root = Path(td)
        (root/'model.json').write_bytes(encode(model))
        with NativeSession(binary,root) as native:
            require(native.identity==expected_identity,'Drawer replay native identity differs')
            return native.call('spatial_solve',dict(path='model.json',load_factor=1))


def entries_for(d,configuration):
    for entry in d.get('load_entries',[]):
        obs = decode(entry['observation_text'].encode())
        if obs['configuration']==configuration:
            yield entry,obs


def background_file(pid):
    return 'without_'+pid+'.json'


def reproduce(d,c,folder,identity,binary=None,create=False):
    """Reconstruct the reaction from saved native node fields; optionally re-solve both models."""
    result = {p['id']:dict(status='unknown') for p in d['contents']}
    entries = list(entries_for(d,c['id']))
    if not entries:
        return result
    model = decode((folder/'model.json').read_bytes())
    full = decode((folder/'native_result.json').read_bytes(),32*1024*1024)
    if binary is not None and not create:
        require(solve(model,binary,identity)==full,'Full native solve differs on replay')
    for entry,obs in entries:
        pid = entry['payload']
        load = next(v for v in model['loads'] if v['id']=='payload_'+pid)
        arm = observed_arm(obs)
        p = next(p for p in d['contents'] if p['id']==pid)
        force = [p['mass_kg']*a for a in d['acceleration_m_s2']]
        wrench = force+cross(arm,force)
        require(load['local']==0 and load['target']=='drawer' and load['kind']==0
                and matches(load['values'][:3],force,2e-5) and matches(load['values'][3:],wrench[3:],2e-6),
                'Observed source conversion differs from saved nodal load')
        datum = next(n['xyz_m'] for n in model['nodes'] if n['id']==load['target'])
        background = dict(model,loads=[v for v in model['loads'] if v['id']!=load['id']])
        path = folder/background_file(pid)
        if create:
            raw = solve(background,binary,identity)
            path.write_bytes(encode(raw))
        else:
            raw = decode(path.read_bytes(),32*1024*1024)
            if binary is not None:
                require(solve(background,binary,identity)==raw,'Background native solve differs on replay')
        on = reaction_record(model,datum,full)
        off = reaction_record(background,datum,raw)
        delta = minus(on['about_drawer_datum'],off['about_drawer_datum'])
        expected = [-x for x in wrench]
        require(matches(delta[:3],expected[:3],2e-5) and matches(delta[3:],expected[3:],2e-6),
                'Replayed support contribution differs from source equilibrium')
        result[pid]=dict(status='reproduced',observation_sha256=entry['observation_sha256'],
                         arm_m=arm,compiled_load=load,datum_world_m=datum,full=on,background=off,
                         support_contribution=delta,expected_support_contribution=expected)
    return result
