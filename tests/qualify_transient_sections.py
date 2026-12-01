#!/usr/bin/env python3
"""Independent cut free-body quadrature, stress roots, lineage and guard checks."""
import argparse
import copy
import json
import math
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from loaded_braced_assembly import read_record
from nonlinear_braced_assembly import execute
from transient_sections import read


def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace',required=True,type=Path);p.add_argument('--base',required=True,type=Path);p.add_argument('--native',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args();checks=0;values=0
    def check(ok,label):
        nonlocal checks
        checks+=1
        if not ok:raise AssertionError(label)
    def unchanged(x,y):
        nonlocal values
        if isinstance(x,dict):
            for key,v in x.items():unchanged(v,y[key])
        elif isinstance(x,list):
            check(len(x)==len(y),'Same numerical array size')
            for v,w in zip(x,y):unchanged(v,w)
        elif isinstance(x,(float,int)):
            values+=1
            if x!=y:raise AssertionError('Recovery changed accepted numerical result')
        else:check(x==y,'Same legacy result field')
    report=read(a.workspace);gpoints,gweights=np.polynomial.legendre.leggauss(4);worst_force=worst_polynomial=worst_stress=0.
    for name in report['cases']:
        record=read_record(a.workspace,name);prior=read_record(a.base,name);r=record['result'];scene=json.loads(record['model_text']);q=json.loads(record['request_text']);unchanged(prior['result'],r)
        check(record['baseline_record_sha256']==prior['content_sha256'],'Exact baseline lineage')
        check(r['section_envelope']['observations']==q['steps']+1,'Every accepted public tick plus initial state observed')
        dofs={(v['id'],v['component']):i for i,v in enumerate(r['full_order'])};nodes={n['id']:n for n in scene['nodes']};materials={v['id']:v for v in scene['materials']};sections={v['id']:v for v in scene['sections']}
        envelopes={v['id']:v for v in r['section_envelope']['members']}
        for sample in r['samples'][::max(1,len(r['samples'])//5)]:
            fields={v['id']:v for v in sample['members']};recovered={v['id']:v for v in sample['sections']};u=np.array(sample['total_u']);T=np.zeros((len(r['full_order']),r['free_coordinates']))
            for i,terms in enumerate(r['expansion']):
                for col,value in terms:T[i,int(col)]=value
            velocity=T@np.array(sample['v']);acceleration=T@np.array(sample['a'])
            for member in scene['members']:
                field=fields[member['id']];native=recovered[member['id']];na,nb=nodes[member['node_a']],nodes[member['node_b']];indices=[dofs[node,j] for node in (na['id'],nb['id']) for j in range(3)]
                reference=np.array([nb['x_m']-na['x_m'],nb['y_m']-na['y_m']]);L=float(np.linalg.norm(reference));current=reference+u[indices[3:5]]-u[indices[:2]];l=float(np.linalg.norm(current));c,s=reference/L;cc,ss=current/l;R=np.array([[c,s],[-s,c]]);C=np.array([[cc,ss],[-ss,cc]])
                sec=sections[member['section']];area=sec['width_m']*sec['height_m'];modulus=area*sec['height_m']/6;rho=materials[member['material']]['density_kg_m3']*area;brace=field['brace_state']!=0
                local=np.zeros(6);motion=acceleration[indices]+velocity[indices]
                for end in range(2):local[3*end:3*end+2]=R@motion[3*end:3*end+2];local[3*end+2]=motion[3*end+2]
                def shape(t):
                    N=np.zeros((2,6));N[0,0]=1-t;N[0,3]=t
                    N[1,[1,2,4,5]]=[1-t,0,t,0] if brace else [1-3*t*t+2*t**3,L*(t-2*t*t+t**3),3*t*t-2*t**3,L*(-t*t+t**3)]
                    return N
                gravity=np.array(q['section_gravity_m_s2']);equivalent=np.zeros(6)
                def body(t):return (L/l)*rho*C@(gravity-R.T@shape(t)@local)
                for point,weight in zip(gpoints,gweights):
                    t=(point+1)/2;N=shape(t);equivalent+=L*weight/2*rho*N.T@(R@gravity-N@local)
                for end in range(2):equivalent[3*end:3*end+2]=C@R.T@equivalent[3*end:3*end+2]
                normal=field['axial_force_n']+equivalent[0];Ma,Mb=field['end_moment_nm'];shear=(Ma+Mb)/l-equivalent[1];moment=-Ma+equivalent[2]
                for station in (0.,.17,.5,.83,1.):
                    force=np.zeros(2);weighted=0.
                    for point,weight in zip(gpoints,gweights):
                        t=station*(point+1)/2;b=body(t);force+=station*weight/2*b;weighted+=station*weight/2*(station-t)*b[1]
                    expected=[normal-l*force[0],0 if brace else shear+l*force[1],0 if brace else moment+l*station*shear+l*l*weighted]
                    for key,truth in zip(('normal_n','shear_n','moment_nm'),expected):
                        found=float(np.polynomial.polynomial.polyval(station,native[key]));error=abs(found-truth);worst_polynomial=max(worst_polynomial,error);check(error<1e-6,'Independent cut free-body section resultant')
                polys=[];candidate=[]
                for face in (-1,1):
                    stress=np.polynomial.Polynomial(native['normal_n'])/area+face*np.polynomial.Polynomial(native['moment_nm'])/modulus;roots=stress.deriv().roots();stations=[0.,1.]+[float(t.real) for t in roots if abs(t.imag)<1e-7 and 0<t.real<1]
                    candidate.extend((abs(stress(t)),t,face) for t in stations);polys.append(stress)
                peak=max(candidate,key=lambda v:v[0]);error=abs(peak[0]-native['maximum_stress_pa']);worst_stress=max(worst_stress,error);check(error<1e-4+1e-10*peak[0],'Independent polynomial stress extrema')
                check(abs(max(abs(p(native['stress_station'])) for p in polys)-peak[0])<1e-4,'Reported station achieves peak')
                check(envelopes[member['id']]['maximum_stress_pa']+1e-7>=peak[0],'All-tick envelope includes stored snapshots')
                if brace:check(not native['bending_available'] and max(abs(np.array(native['moment_nm'])))==0,'Axial brace acquires no artificial bending')
        check(all(v['force_end_closure_n']<1e-6 for v in envelopes.values()),'Independent force closure screen')
    record=read_record(a.workspace,'static-+0');scene=json.loads(record['model_text']);q=json.loads(record['request_text'])
    q['section_gravity_m_s2'][1]=-8.;r,code=execute(a.native,scene,q);check(code==2 and 'disagrees' in r.get('diagnostic',''),'Gravity provenance mismatch refuses')
    q=json.loads(record['request_text']);bad=copy.deepcopy(scene);bad['loads']=[l for l in bad['loads'] if l['id']!='member-g-'+bad['members'][0]['id']+'-a'];r,code=execute(a.native,bad,q);check(code==2 and 'allocation' in r.get('diagnostic',''),'Missing member gravity refuses')
    for key,v in report['diagnostics']['time'].items():check(v['status']=='within_tolerance','Declared member stress time-convergence screen '+key)
    result=dict(checks=checks,prior_numerical_values_unchanged=values,maximum_cut_quadrature_difference=worst_polynomial,maximum_stress_extremum_difference_pa=worst_stress,scope='Independent Gauss cut-body forces and NumPy polynomial roots at stored snapshots; native envelopes cover all public ticks. No independent whole-assembly trajectory or between-tick extrema claim.')
    a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))


if __name__=='__main__':main()
