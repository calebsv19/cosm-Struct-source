#!/usr/bin/env python3
"""Independent AD, quadrature and force checks on saved full-assembly reversals."""
import argparse
import json
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from cyclic_frame.lifecycle import read_record
from cyclic_frame.diagnostics import assess, compare
from ss4.storage import Workspace
from ss4.contracts import encode
from frame_connections_reference import assemble
import slack_brace_reference as ref


def qualify(record):
    model=json.loads(record['model_text']);q=json.loads(record['request_text']);r=record['result']
    assert r['status']=='completed', r['diagnostic']
    index={x['id']:i for i,x in enumerate(model['nodes'])}
    n=r['free_coordinates'];T=np.zeros((3*len(index),n))
    for d,row in zip(r['full_order'],r['expansion']):
        for column,value in row:T[3*index[d['id']]+d['component'],int(column)]=value
    def full(values):
        out=np.zeros(3*len(index))
        for d,v in zip(r['full_order'],values):out[3*index[d['id']]+d['component']]=v
        return out
    ref.BRACES={x['member']:x['slack_m'] for x in q['braces']}
    physical=assemble(model,ref.BRACES)
    Z=physical['nullspace'];M=ref.mass_matrix(model,q['masses'],ref.BRACES)
    assert Z.shape==T.shape and np.linalg.norm(Z@(Z.T@T)-T)<1e-10
    native=np.asarray(r['mass']).reshape(n,n)
    mass_error=np.linalg.norm(native-T.T@M@T)/np.linalg.norm(native)
    assert mass_error<1e-11
    samples=r['samples'];times=[0.,.06,.18,.30,.42,.48,.6,r['final']['time_s']]
    choices={min(range(len(samples)),key=lambda i:abs(samples[i]['time_s']-t)) for t in times}
    # Include the largest stored slack population, rather than testing only taut states.
    choices.add(max(range(len(samples)),key=lambda i:sum(x['brace_state']==1 for x in samples[i]['members'])))
    max_force=max_energy=max_equilibrium=0.;checks=2
    for i in sorted(choices):
        s=samples[i];energy,gradient,K=ref.evaluate(model,full(s['total_u']))
        force_error=max(abs(gradient-full(s['elastic'])))
        energy_error=abs(energy-s['strain_energy_j'])
        assert force_error<3e-6 and energy_error<2e-7
        velocity=T@np.asarray(s['v']);acceleration=T@np.asarray(s['a'])
        assert abs(velocity@M@velocity/2-s['kinetic_energy_j'])<2e-7
        assert max(abs(M@acceleration-full(s['inertial'])))<3e-6
        residual=T.T@(gradient+M@acceleration+full(s['damping'])-full(s['applied']))
        eq_error=max(abs(residual));assert eq_error<4e-6
        force_balance=full(s['elastic'])+full(s['inertial'])+full(s['damping'])-full(s['applied'])-full(s['constraint'])
        assert max(abs(force_balance))<4e-6
        kr=T.T@K@T;sc=np.sqrt(np.maximum(abs(np.diag(kr)),max(1e-30,max(abs(np.diag(kr)))*1e-14)))
        assert np.linalg.eigvalsh(kr/sc[:,None]/sc[None,:])[0]>-1e-9
        checks+=7
        for member in s['members']:
            if not member['brace_state']:continue
            assert member['axial_force_n']>=0 and member['energy_j']>=0 and member['end_moment_nm']==[0,0]
            checks+=1
            if member['brace_state']==1:
                assert member['axial_force_n']==0 and member['energy_j']==0
                checks+=1
        max_force=max(max_force,force_error);max_energy=max(max_energy,energy_error);max_equilibrium=max(max_equilibrium,eq_error)
    d=assess(record['experiment'],r,model,q)
    return dict(checks=checks, sampled_states=len(choices), mass_relative_error=float(mass_error),
                maximum_internal_force_error_n=float(max_force), maximum_energy_error_j=float(max_energy),
                maximum_equilibrium_error_n=float(max_equilibrium), confidence=d['confidence'],
                repeatedly_switching_parents=d['repeatedly_switching_parents'], relative_energy_defect=d['relative_energy_defect'])


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--requests',nargs='+',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    ws=Workspace(a.workspace);records={name:read_record(ws,name) for name in a.requests}
    out=dict(cases={name:qualify(record) for name,record in records.items()})
    if 'coarse' in records and 'fine' in records:out['time_comparison']=compare(records['coarse'],records['fine'])
    a.output.write_bytes(encode(out));print(json.dumps(out,indent=2))
