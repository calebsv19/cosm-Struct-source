#!/usr/bin/env python3
"""Finest-mesh independent static operators and dense stress-difference bounds."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from section_mesh import read,gather,CONTRACT
from section_mesh_diagnostics import parents,integrity
from ss4.contracts import digest
import slack_brace_reference as ref


def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args();report=read(a.workspace);records=gather(a.workspace,report);checks=0;errors={}
    def check(v,label):
        nonlocal checks
        checks+=1
        if not v:raise AssertionError(label)
    check(report['contract']==CONTRACT,'Declared contract unchanged')
    for path,h in report['source_inputs'].items():check(digest(Path(path).read_bytes())==h,'Diagnostic source identity')
    for name,record in records.items():
        n=int(name.split('-')[0][1:]);r=record['result'];scene=json.loads(record['model_text']);q=json.loads(record['request_text'])
        check(r['free_coordinates']==30*n+12<=256,'Coordinate budget');check(len(scene['members'])==10*n+4,'Physical member subdivision count');check(integrity(record)['status']=='within_tolerance','Mass/gravity/energy/closure')
        check(len(q['braces'])==4 and all(law['slack_m']==0 for law in q['braces']),'Brace law unchanged')
        for rows in parents(scene).values():
            count=len(rows);nodes={v['id']:v for v in scene['nodes']};start=nodes[rows[0]['node_a']];end=nodes[rows[-1]['node_b']];direction=np.array([end['x_m']-start['x_m'],end['y_m']-start['y_m']]);L2=float(direction@direction)
            envelope={m['id']:m for m in r['section_envelope']['members']}
            for i,e in enumerate(rows):
                value=envelope[e['id']];s=value['stress_station'];va=nodes[e['node_a']];vb=nodes[e['node_b']];position=(1-s)*np.array([va['x_m'],va['y_m']])+s*np.array([vb['x_m'],vb['y_m']]);station=float((position-np.array([start['x_m'],start['y_m']]))@direction/L2)
                check(abs(station-(i+s)/count)<1e-12,'Independent geometric material-station mapping')
    for label in ('m8-static--1','m8-static-+0','m8-static-+1'):
        record=records[label];r=record['result'];scene=json.loads(record['model_text']);q=json.loads(record['request_text']);ref.BRACES={x['member']:x['slack_m'] for x in q['braces']};expected=ref.solve(scene,q['masses'],ref.BRACES)
        index={n['id']:i for i,n in enumerate(scene['nodes'])};T=np.zeros((3*len(index),r['free_coordinates']));U=np.zeros(3*len(index))
        for entry,terms,u in zip(r['full_order'],r['expansion'],r['equilibrium_u']):
            i=3*index[entry['id']]+entry['component'];U[i]=u
            for col,value in terms:T[i,int(col)]=value
        n=r['free_coordinates'];K=np.array(r['stiffness']).reshape(n,n);M=np.array(r['mass']).reshape(n,n);du=float(np.max(abs(U-expected['u'])));dk=float(np.linalg.norm(K-T.T@expected['K']@T)/np.linalg.norm(K));dm=float(np.linalg.norm(M-T.T@expected['M']@T)/np.linalg.norm(M))
        check(du<1e-10,'Independent finest AD/SVD equilibrium');check(dk<1e-10,'Independent finest held tangent');check(dm<1e-11,'Independent finest quadrature mass');errors[label]=dict(displacement_m=du,tangent_relative=dk,mass_relative=dm)
    # A separate dense material-coordinate sampler must be bounded by the exact
    # polynomial-difference extrema. It does not use the diagnostic evaluator.
    for left,right,comparison in [('m7-vibration-250us','m8-vibration-250us',report['assessment']['mesh']['7_8']['vibration-250us']),('m8-vibration-250us','m8-vibration-125us',report['assessment']['time']['8'])]:
        A,B=records[left],records[right];sa,sb=json.loads(A['model_text']),json.loads(B['model_text']);ga,gb=parents(sa),parents(sb);sec={s['id']:s for s in sa['sections']}
        for sample_index in (0,20,40,60,80):
            xa={s['id']:s for s in A['result']['samples'][sample_index]['sections']};yb={s['id']:s for s in B['result']['samples'][sample_index]['sections']}
            for parent,rows in ga.items():
                if parent.startswith('brace-'):continue
                worst=0
                for station in np.linspace(0,1,97):
                    values=[]
                    for groups,fields in ((ga,xa),(gb,yb)):
                        rows=groups[parent];j=min(int(station*len(rows)),len(rows)-1);s=station*len(rows)-j;e=rows[j];section=sec[e['section']];area=section['width_m']*section['height_m'];modulus=area*section['height_m']/6;f=fields[e['id']]
                        N=sum(value*s**i for i,value in enumerate(f['normal_n']));M=sum(value*s**i for i,value in enumerate(f['moment_nm']));values.append(np.array([N/area-M/modulus,N/area+M/modulus]))
                    worst=max(worst,float(np.max(abs(values[0]-values[1]))))
                peaks=[m['maximum_stress_pa'] for m in B['result']['section_envelope']['members'] if m['id'].rsplit('-e',1)[0]==parent];relative=worst/max(peaks);check(relative<=comparison['parent_field_differences'][parent]+1e-10,'Independent dense difference bounded by polynomial extrema')
    capacity=json.loads((a.workspace/'capacity-9.json').read_text());check(capacity['predicted_free_coordinates']==282 and '256' in capacity['result']['diagnostic'],'Actual next uniform-mesh refusal')
    result=dict(checks=checks,independent_finest_static=errors,status=report['assessment']['status'],scope='Independent AD/SVD/quad operators on finest held cases and dense field-difference bounds. Selected successive mesh/time differences remain distinct from continuum error.');a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))


if __name__=='__main__':main()
