#!/usr/bin/env python3
"""Admission boundaries for exact brace leaf-rotation elimination."""
import argparse
import copy
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from axial_brace_inertia import condense_rotations
from loaded_braced_assembly import read_record
from nonlinear_braced_assembly import execute
from slack_braces import model


def main():
    p=argparse.ArgumentParser();p.add_argument('--native',required=True,type=Path);p.add_argument('--workspace',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    scene,masses=model();new=condense_rotations(scene,masses)
    assert len(new['connections'])==len(scene['connections'])+8
    assert scene['connections']!=new['connections']
    checks=2;leaf='brace-1-0-a'
    for kind in ('moment','inertia','support','second_member','second_spring'):
        s=copy.deepcopy(scene);m=copy.deepcopy(masses)
        if kind=='moment':s['loads'].append(dict(id='bad',kind='nodal',target=leaf,components=[0,0,1,0,0,0],pressure_pa=0))
        elif kind=='inertia':m.append(dict(id='bad',node=leaf,mass_kg=0,inertia_kg_m2=1))
        elif kind=='support':s['supports'].append(dict(id='bad',node=leaf,dof_mask=4))
        elif kind=='second_member':s['members'].append(dict(s['members'][0],id='bad',node_a=leaf))
        else:s['connections'].append(dict(next(j for j in s['connections'] if j['id']==leaf+'-elastic'),id='bad'))
        try:condense_rotations(s,m)
        except ValueError:checks+=1
        else:raise AssertionError('Unsafe condensation admitted: '+kind)
    record=read_record(a.workspace,'static-+0');q=json.loads(record['request_text'])
    # Old rotational springs with new zero-rotation mass must refuse honestly.
    r,code=execute(a.native,scene,q)
    assert code==2 and r['status']=='refused' and 'algebraic' in r['diagnostic'];checks+=1
    q['brace_inertia']='unknown';r,code=execute(a.native,new,q)
    assert code==2 and r['status']=='refused';checks+=1
    a.output.write_text(json.dumps(dict(checks=checks,status='passed',uncondensed_rotation='refused_without_fake_mass'),indent=2)+'\n')
    print(f'axial inertia admission guards: {checks} checks passed')


if __name__=='__main__':main()
