#!/usr/bin/env python3
"""Replay the accepted axial-inertia frame with explicit section recovery."""
import argparse
import json
from pathlib import Path
from braced_frame_assembly import encoded
from nonlinear_braced_assembly import execute
from loaded_braced_assembly import read_record
from slack_braces import binding,read as read_base,summary
from slack_braces_diagnostics import assess
from ss4.contracts import digest,require
from ss4.storage import Workspace


def diagnostics(records):
    cases={}
    for name,record in records.items():
        r=record['result'];envelope=r['section_envelope'];beam=[m for m in envelope['members'] if not m['axial_only']];braces=[m for m in envelope['members'] if m['axial_only']]
        peak=max(beam,key=lambda m:m['maximum_stress_pa'])
        closure=[dict(id=m['id'],moment_relative=m['moment_end_closure_nm']/max(1.,m['maximum_moment_nm']),force_error_n=m['force_end_closure_n']) for m in beam]
        cases[name]=dict(peak_beam=peak,brace_axial_constitutive_warnings=[m['id'] for m in braces if m['axial_constitutive_warning']],braces_without_transverse_equilibrium=[m['id'] for m in braces if m['unresolved_transverse_line_load_coefficient_bound_n_m']>1e-8],maximum_moment_closure_relative=max(m['moment_relative'] for m in closure),maximum_force_closure_n=max(m['force_error_n'] for m in closure),moment_closure_status='within_screen' if all(m['moment_relative']<=.001 for m in closure) else 'reference_inertia_geometry_warning',observations=envelope['observations'])
    time={}
    for coarse,fine in [('1000','500'),('500','250')]:
        a=records['vibration-'+coarse+'us'];b=records['vibration-'+fine+'us']
        require(json.loads(a['request_text'])['section_gravity_m_s2']==json.loads(b['request_text'])['section_gravity_m_s2'],'Section gravity subject mismatch')
        x={m['id']:m for m in a['result']['section_envelope']['members']};y={m['id']:m for m in b['result']['section_envelope']['members']};differences={k:abs(x[k]['maximum_stress_pa']-v['maximum_stress_pa'])/max(1.,v['maximum_stress_pa']) for k,v in y.items() if not v['axial_only']};worst=max(differences,key=differences.get)
        time[coarse+'_'+fine]=dict(maximum_member_peak_stress_relative_difference=differences[worst],worst_member=worst,status='within_tolerance' if differences[worst]<=.05 else 'needs_refinement',scope='Per-member beam/column spatial stress extrema at public ticks. No between-tick extrema certificate.')
    return dict(cases=cases,time=time,limits=dict(member_stress_relative=.05,current_chord_moment_closure_relative=.001),motion_energy_gravity=assess(records),scope='Equilibrated line-resultant reconstruction from accepted nodal actions and distributed gravity/inertia/mass damping. Moment closure exposes fixed-reference inertia in deformed geometry. Axial brace estimates remain separate from constitutive tension and do not acquire bending/capacity.')


def read(root):
    root=Path(root);report=json.loads((root/'summary.json').read_text());seal=report.pop('content_sha256');require(digest(encoded(report))==seal,'Section summary seal mismatch')
    for name in report['cases']:read_record(root,name)
    report['content_sha256']=seal;return report


def run(binary,base,root):
    baseline=read_base(base);native=binding(binary);root=Path(root).resolve();root.mkdir(parents=True,exist_ok=False);ws=Workspace(root);records={};cases={}
    for name in baseline['cases']:
        prior=read_record(base,name);scene=json.loads(prior['model_text']);q=json.loads(prior['request_text']);require(q.get('brace_inertia')=='linear','Section study requires the accepted axial-inertia model')
        q['section_gravity_m_s2']=[0.,-9.80665];r,code=execute(binary,scene,q);require(code==0,'Section replay failed '+name+': '+r.get('diagnostic',''))
        record=dict(scene_sha256=digest(encoded(scene)),request_sha256=digest(encoded(q)),model_text=encoded(scene).decode(),request_text=encoded(q).decode(),native=native,baseline_record_sha256=prior['content_sha256'],result=r);record['content_sha256']=digest(encoded(record));ws.publish(name+'-result.json',encoded(record));records[name]=read_record(root,name);cases[name]=summary(r);print(name,json.dumps(cases[name]),flush=True)
    report=dict(schema='structural_sim_transient_section_study_v1',cases=cases,native=native,baseline_summary_sha256=baseline['content_sha256'],author_source_sha256=digest(Path(__file__).read_bytes()),diagnostics=diagnostics(records));report['content_sha256']=digest(encoded(report));ws.publish('summary.json',encoded(report));read(root);print(json.dumps(report['diagnostics'],indent=2));return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--native',type=Path);p.add_argument('--base',type=Path);p.add_argument('--workspace',required=True,type=Path);p.add_argument('--read',action='store_true');a=p.parse_args()
    if a.read:print(json.dumps(read(a.workspace),indent=2))
    else:
        if a.native is None or a.base is None:p.error('Run needs native and sealed baseline workspace')
        run(a.native,a.base,a.workspace)
