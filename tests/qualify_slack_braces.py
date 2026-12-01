#!/usr/bin/env python3
"""Independent AD equilibrium/field checks, time refinement and scalar RK4 oracle."""
import argparse,copy,json,math
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from loaded_braced_assembly import read_record
from nonlinear_braced_assembly import execute
from slack_braces import request
import slack_brace_reference as ref

p=argparse.ArgumentParser();p.add_argument('--workspace',required=True,type=Path);p.add_argument('--native',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args();checks=0;metrics={}
def check(v,label):
    global checks
    checks+=1
    if not v:raise AssertionError(label)
def authored(result,values,scene):
    ix={n['id']:i for i,n in enumerate(scene['nodes'])};out=np.zeros(3*len(ix))
    for dof,x in zip(result['full_order'],values):out[3*ix[dof['id']]+dof['component']]=x
    return out
def expansion(result,scene):
    ix={n['id']:i for i,n in enumerate(scene['nodes'])};T=np.zeros((3*len(ix),result['free_coordinates']))
    for dof,row in zip(result['full_order'],result['expansion']):
        for col,value in row:T[3*ix[dof['id']]+dof['component'],int(col)]=value
    return T
records={f.stem.removesuffix('-result'):read_record(a.workspace,f.stem.removesuffix('-result')) for f in a.workspace.glob('*-result.json')}
for name,record in records.items():
    scene=json.loads(record['model_text']);q=json.loads(record['request_text']);r=record['result'];ref.BRACES={law['member']:law['slack_m'] for law in q['braces']};T=expansion(r,scene)
    check(r['mass_kg']>0,'Positive mass');check(r['minimum_brace_force_n']==0 and r['maximum_slack_force_n']==0,'No compression or slack force')
    check(r['maximum_recovered_energy_difference_j']<1e-7,'Work-conjugate recovered member/joint energy')
    M=ref.mass_matrix(scene,q['masses'],ref.BRACES if q.get('brace_inertia')=='linear' else ())
    selected=r['samples'][::max(1,len(r['samples'])//5)]
    for sample in selected:
        u=authored(r,sample['total_u'],scene);energy,g,K=ref.evaluate(scene,u);native_g=authored(r,sample['elastic'],scene)
        check(max(abs(g-native_g))<2e-6,'Independent Jet gradient vs native total force')
        check(abs(energy-sample['strain_energy_j'])<1e-7,'Independent scalar energy')
        velocity=T@np.array(sample['v']);acceleration=T@np.array(sample['a'])
        check(abs(float(velocity@M@velocity/2)-sample['kinetic_energy_j'])<1e-8,'Independent quadrature kinetic energy')
        check(max(abs(M@acceleration-authored(r,sample['inertial'],scene)))<1e-6,'Independent quadrature inertia forces')
        check(np.linalg.eigvalsh(T.T@K@T)[0]>0,'Positive physical tangent independently checked')
    if name.startswith('static'):
        expected=ref.solve(scene,q['masses'],ref.BRACES if q.get('brace_inertia')=='linear' else ());u=authored(r,r['equilibrium_u'],scene)
        check(max(abs(expected['u']-u))<1e-10,'Independent SVD/AD held equilibrium')
        native_k=np.array(r['stiffness']).reshape(T.shape[1],-1);native_m=np.array(r['mass']).reshape(T.shape[1],-1)
        check(np.linalg.norm(native_k-T.T@expected['K']@T)/np.linalg.norm(native_k)<1e-11,'Independent held tangent')
        check(np.linalg.norm(native_m-T.T@expected['M']@T)/np.linalg.norm(native_m)<1e-11,'Independent quadrature inertia')
        expected_weight=-sum(l['components'][1] for l in scene['loads']);initial=r['samples'][0];base=[i for i,d in enumerate(r['full_order']) if d['component']==1 and d['id'] in ('n00','n01','n02')]
        check(abs(sum(initial['constraint'][i] for i in base)-expected_weight)<1e-6,'Base reaction/full gravity balance')
# Fine histories are compared on identical physical full coordinate ordering.
for coarse,fine in [('1000','500'),('500','250'),('250','125'),('125','50')]:
    if 'vibration-'+coarse+'us' not in records or 'vibration-'+fine+'us' not in records:continue
    x=records['vibration-'+coarse+'us']['result'];y=records['vibration-'+fine+'us']['result']
    if x['status']!='completed' or y['status']!='completed':metrics['time_'+coarse+'_'+fine]={'status':'stopped_case_not_convergence_evidence'};continue
    X=np.array([s['total_u'] for s in x['samples']])-np.array(x['equilibrium_u']);Y=np.array([s['total_u'] for s in y['samples']])-np.array(y['equilibrium_u']);trans=[i for i,d in enumerate(y['full_order']) if d['component']<2];error=float(np.max(abs(X[:,trans]-Y[:,trans]))/np.max(abs(Y[:,trans])))
    metrics['time_'+coarse+'_'+fine]=dict(relative_motion_difference=error,coarse_switches=x['final']['brace_switches'],fine_switches=y['final']['brace_switches'],coarse_energy_defect=x['maximum_energy_defect_j'],fine_energy_defect=y['maximum_energy_defect_j'])
# Scalar parallel elastic bar + unilateral brace: exact axial mass and force law.
scene=json.loads((Path(__file__).resolve().parents[1]/'examples/cantilever_nodal.json').read_text());scene['materials'][0]['youngs_modulus_pa']=2e7;scene['materials'][0]['density_kg_m3']=600;scene['loads']=[];scene['members'].append(dict(scene['members'][0],id='brace'));scene['supports'].append(dict(id='guide',node='b',dof_mask=6));scene['gravity_m_s2']=[0,0,0]
# Force/mass oracle is independently integrated with RK4 at two fine grids.
k=2e7*.1*.2/2;mass=2*600*.1*.2*2/3;gap=.0001

def forcing(t):return 100*math.sin(2*math.pi*t/.24)**3 if t<.24 else 0.
def rhs(t,u,v):return v,(forcing(t)-mass*v-k*u-k*max(u-gap,0))/mass

def integrate(h):
    u=v=0.;history=[0.];taut=False;events=[]
    for tick in range(round(.32/h)):
        t=tick*h;a1,b1=rhs(t,u,v);a2,b2=rhs(t+h/2,u+h*a1/2,v+h*b1/2);a3,b3=rhs(t+h/2,u+h*a2/2,v+h*b2/2);a4,b4=rhs(t+h,u+h*a3,v+h*b3);u+=h*(a1+2*a2+2*a3+a4)/6;v+=h*(b1+2*b2+2*b3+b4)/6
        if (u>gap)!=taut:events.append(t+h);taut=u>gap
        if (tick+1)%round(.004/h)==0:history.append(u)
    return np.array(history),events
R,events=integrate(.0000025);Rfine,fine_events=integrate(.00000125);check(max(abs(R-Rfine))<1e-9,'Independent RK4 oracle refinement')
errors=[]
for dt in (.001,.0005,.00025):
    steps=round(.32/dt);q=dict(brace_inertia='linear',masses=[],excitation=[0,0,0,100,0,0],dt_s=dt,steps=steps,sample_every=round(.004/dt),braces=[dict(member='brace',slack_m=gap)],factors=[forcing((j+1)*dt)/100 for j in range(steps)])
    r,code=execute(a.native,scene,q);check(code==0,'Scalar trajectory completes');ix=next(i for i,d in enumerate(r['full_order']) if d['id']=='b' and d['component']==0);U=np.array([s['total_u'][ix] for s in r['samples']]);errors.append(float(max(abs(U-Rfine))/max(abs(Rfine))));check(r['final']['brace_switches']==len(fine_events)>=2,'Scalar switch count matches independent RK4 crossings');check(all(any(e['bracket_start_s']-dt<=t<=e['bracket_end_s']+dt for e in r['switches']) for t in fine_events),'Scalar independent switch times agree within one macro-grid uncertainty')
check(errors[-1]<.002 and errors[-1]<errors[0]/4,'Independent scalar trajectory accuracy/refinement')
metrics['scalar_reference']=dict(relative_errors=errors,rk4_reference_difference_m=float(max(abs(R-Rfine))),independent_switch_count=len(fine_events))
for name,record in records.items():
    if not name.startswith('vibration'):continue
    r=record['result'];held=np.array(r['equilibrium_internal'])-np.array(r['equilibrium_constraint']);u0=np.array(r['equilibrium_u']);peak=0.
    for sample in r['samples']:
        du=np.array(sample['total_u'])-u0;incremental=sample['strain_energy_j']-r['held_energy_j']-float(held@du)
        peak=max(peak,abs(incremental)+sample['kinetic_energy_j'])
    ratio=r['maximum_energy_defect_j']/max(peak,1e-10)
    metrics['energy_'+name]=dict(relative_defect=ratio,peak_incremental_energy_j=peak,status='within_tolerance' if r['status']=='completed' and ratio<=1e-4 else 'not_within_tolerance')
a.output.write_text(json.dumps(dict(checks=checks,metrics=metrics),indent=2)+'\n');print(json.dumps(dict(checks=checks,metrics=metrics),indent=2))
