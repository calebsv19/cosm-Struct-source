#!/usr/bin/env python3
"""Exact leaf-rotation condensation and comparison of sealed brace studies."""
import argparse
import copy
import json
from pathlib import Path


def condense_rotations(scene,masses):
    """Zero leaf moment gives k(theta_leaf-theta_frame)=0 exactly.

    Only unloaded axial-only leaf rotations qualify. Translations and their
    finite attachment springs retain their original physical meaning.
    This is authoring elimination, not general differential-algebraic dynamics.
    """
    scene=copy.deepcopy(scene)
    braces={e['id']:e for e in scene['members'] if e['id'].startswith('brace-')}
    leaves={e['node_'+end] for e in braces.values() for end in ('a','b')}
    for leaf in sorted(leaves):
        incident=[e for e in scene['members'] if leaf in (e['node_a'],e['node_b'])]
        joints=[j for j in scene['connections'] if leaf in (j['node_a'],j['node_b']) and j['dof_mask']&4]
        if len(incident)!=1 or incident[0]['id'] not in braces or len(joints)!=1:
            raise ValueError('Rotation condensation requires an exclusive axial leaf and one rotational spring')
        joint=joints[0]
        if joint['kind']!='elastic' or joint['dof_mask']!=7 or joint['stiffness'][2]<=0:
            raise ValueError('Unsupported brace leaf attachment')
        if any(l['kind']=='nodal' and l['target']==leaf and l['components'][2]!=0 for l in scene['loads']):
            raise ValueError('Applied brace leaf moment cannot be discarded')
        if any(m['node']==leaf and m.get('inertia_kg_m2',0)!=0 for m in masses):
            raise ValueError('A massive brace rotation cannot be statically condensed')
        if any(s['node']==leaf and s['dof_mask']&4 for s in scene['supports']):
            raise ValueError('Supported leaf rotation needs a separate constraint treatment')
        scene['connections'].append(dict(joint,id=leaf+'-rotation',kind='rigid',dof_mask=4,stiffness=[0.]*6))
        joint['dof_mask']=3;joint['stiffness'][2]=0.
    return scene


def compare(beam,linear):
    import numpy as np
    from confidence.modes import assignment,mac,subspace_mac
    from slack_braces import read
    from loaded_braced_assembly import read_record
    read(beam);read(linear)
    report=dict(static={},vibration={},scope='Same reference geometry, member/payload mass and loads; axial line inertia with exact unloaded leaf-rotation condensation. Frequency ordering alone is not mode identity.')
    for name in ('static--1','static-+0','static-+1','vibration-1000us','vibration-500us','vibration-250us'):
        x=read_record(beam,name)['result'];y=read_record(linear,name)['result']
        if x['full_order']!=y['full_order']:raise ValueError('Different physical full coordinate ordering')
        def modes(r):
            n=r['free_coordinates'];K=np.array(r['stiffness']).reshape(n,n);M=np.array(r['mass']).reshape(n,n)
            inv=np.linalg.solve(np.linalg.cholesky(M).T,np.eye(n));lam,phi=np.linalg.eigh(inv.T@K@inv)
            return np.sqrt(lam)/(2*np.pi),inv@phi,M
        fx,px,mx=modes(x);fy,py,my=modes(y)
        row=dict(beam_free_coordinates=x['free_coordinates'],linear_free_coordinates=y['free_coordinates'],mass_difference_kg=y['mass_kg']-x['mass_kg'],maximum_static_displacement_difference_m=float(np.max(abs(np.array(x['equilibrium_u'])-np.array(y['equilibrium_u'])))),maximum_static_reaction_difference_n=float(np.max(abs(np.array(x['equilibrium_constraint'])-np.array(y['equilibrium_constraint'])))),beam_candidate_frequencies_hz=fx[:16].tolist(),linear_frequencies_hz=fy[:8].tolist())
        # Common physical full-coordinate metric, restricted to translations;
        # correlate low-mode shapes across different reduced bases.
        def shapes(r,p,count):
            T=np.zeros((len(r['full_order']),r['free_coordinates']))
            for i,terms in enumerate(r['expansion']):
                for col,value in terms:T[i,int(col)]=value
            U=T@p[:,:count];return U[[i for i,q in enumerate(r['full_order']) if q['component']<2]]
        X,Y=shapes(x,px,16),shapes(y,py,8)
        metric=np.eye(len(X));scores=mac(Y,X,metric)
        padded=np.zeros((16,16));padded[:8,:]=scores;matched=assignment(padded)[:8]
        row['translation_mac_linear_by_beam']=scores.tolist()
        row['shape_pairs']=[dict(linear_rank=i+1,beam_rank=j+1,linear_frequency_hz=float(fy[i]),beam_frequency_hz=float(fx[j]),translation_mac=float(scores[i,j]),frequency_change_percent=float(100*(fy[i]/fx[j]-1)),shape_status='strong_geometric_match' if scores[i,j]>=.95 else 'unresolved') for i,j in enumerate(matched)]
        row['translation_bank_subspace_mac']=subspace_mac(Y,X[:,matched],metric)
        row['mode_metric_scope']='Existing confidence MAC/one-to-one assignment/subspace kernels, geometric full translations. Eight new lowest modes matched against sixteen legacy candidates; geometric scores alone do not certify physical identity or mass-weighted completeness.'
        if name.startswith('vibration'):
            if x['status']!='completed' or y['status']!='completed':raise ValueError('Stopped trajectories cannot compare')
            if [s['time_s'] for s in x['samples']]!=[s['time_s'] for s in y['samples']]:raise ValueError('Different sample grids')
            trans=[i for i,q in enumerate(y['full_order']) if q['component']<2]
            X=np.array([s['total_u'] for s in x['samples']])-np.array(x['equilibrium_u']);Y=np.array([s['total_u'] for s in y['samples']])-np.array(y['equilibrium_u'])
            row.update(beam_peak_m=x['peak_incremental_translation_m'],linear_peak_m=y['peak_incremental_translation_m'],peak_change_percent=100*(y['peak_incremental_translation_m']/x['peak_incremental_translation_m']-1),maximum_sampled_motion_difference_m=float(np.max(abs(Y[:,trans]-X[:,trans]))),relative_sampled_motion_difference=float(np.max(abs(Y[:,trans]-X[:,trans]))/np.max(abs(Y[:,trans]))),beam_switches=x['final']['brace_switches'],linear_switches=y['final']['brace_switches'],beam_substeps=x['final']['substeps'],linear_substeps=y['final']['substeps'],linear_energy_defect_j=y['maximum_energy_defect_j'])
            report['vibration'][name]=row
        else:report['static'][name]=row
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--beam',required=True,type=Path);p.add_argument('--linear',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    report=compare(a.beam,a.linear);a.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
