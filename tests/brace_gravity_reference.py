"""Independent quadrature, energy reference and gravity recovery qualification.

Run against an existing immutable workspace; this never authors solver results.
"""
import argparse,copy,json,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from brace_gravity.author import mesh,apply,check_model,project
from brace_gravity.recovery import recover,polynomial_extrema
from loaded_braced_assembly import read_record
from ss4.contracts import Refusal
from loaded_assembly_reference import solve
from nonlinear_assembly_reference import Reference

def run(root,binary,trajectory=False):
    checks=0;metrics={};rng=np.random.default_rng(421)
    def check(value,label):
        nonlocal checks
        assert value,label
        checks+=1
    for upper in (5,7,9,10):
        base,masses=mesh(upper);p=read_record(root,f'projection-u{upper}')['result']
        if binary:check(project(binary,base)==p,'Independent build projection equality')
        scene,ledger,meta=apply(base,masses,p);nodes={n['id']:n for n in base['nodes']};secs={s['id']:s for s in base['sections']};mats={m['id']:m for m in base['materials']};compiled={e['id']:e['local_equivalent_gravity'] for e in p['members']}
        points,weights=np.polynomial.legendre.leggauss(4);total=np.zeros(3);expected_mass=0.;work_without_couples=0.
        for e in base['members']:
            a,b=nodes[e['node_a']],nodes[e['node_b']];dx,dy=b['x_m']-a['x_m'],b['y_m']-a['y_m'];L=np.hypot(dx,dy);c,s=dx/L,dy/L;sec=secs[e['section']];rhoA=mats[e['material']]['density_kg_m3']*sec['width_m']*sec['height_m'];g=np.array([-9.80665*s,-9.80665*c]);expected=np.zeros(6);q=rng.normal(size=6);work=0.
            for xi,w in zip(points,weights):
                x=(xi+1)/2;nx=np.array([1-x,0,0,x,0,0]);ny=np.array([0,1-3*x*x+2*x**3,L*(x-2*x*x+x**3),0,3*x*x-2*x**3,L*(-x*x+x**3)])
                force=rhoA*(g[0]*nx+g[1]*ny);expected+=w*L/2*force;work+=w*L/2*float(force@q)
            actual=np.array(compiled[e['id']]);check(np.max(abs(actual-expected))<1e-10,'Independent Hermite gravity integral');check(abs(actual@q-work)<1e-10,'Independent distributed gravity virtual work')
            no_couples=actual.copy();no_couples[[2,5]]=0;work_without_couples=max(work_without_couples,abs((actual-no_couples)@q));expected_mass+=rhoA*L
            for j,n in enumerate((a,b)):
                fx=c*actual[3*j]-s*actual[3*j+1];fy=s*actual[3*j]+c*actual[3*j+1];total+=np.array([fx,fy,n['x_m']*fy-n['y_m']*fx+actual[3*j+2]])
        check(work_without_couples>1,'Force-only allocation fails virtual work');check(abs(expected_mass-p['member_mass_kg'])<1e-9,'Independent member mass');check(abs(total[1]+expected_mass*9.80665)<1e-8,'Member gravity force');check(abs(total[0])<1e-9,'Horizontal gravity force')
        moment=sum(-mats[e['material']]['density_kg_m3']*secs[e['section']]['width_m']*secs[e['section']]['height_m']*np.hypot(nodes[e['node_b']]['x_m']-nodes[e['node_a']]['x_m'],nodes[e['node_b']]['y_m']-nodes[e['node_a']]['y_m'])*9.80665*(nodes[e['node_a']]['x_m']+nodes[e['node_b']]['x_m'])/2 for e in base['members'])
        check(abs(total[2]-moment)<1e-7,'Gravity centroid moment');check(check_model(scene,masses,p)[0]==base,'Derived document reconstruction')
        wrong=copy.deepcopy(scene);wrong['loads'][-1]['components'][2]+=1
        try:check_model(wrong,masses,p)
        except Refusal:checks+=1
        else:raise AssertionError('Changed gravity couple accepted')
    scene=json.loads(read_record(root,'history-u10-250us')['model_text']);record=read_record(root,'history-u10-250us');request=json.loads(record['request_text']);native=record['result'];reference=solve(scene,request['masses']);modal=read_record(root,'modes-u10')['result']
    nodes={n['id']:i for i,n in enumerate(scene['nodes'])};order=np.array([3*nodes[d['id']]+d['component'] for d in native['full_order']]);equilibrium=np.zeros(len(order));equilibrium[order]=native['equilibrium_u']
    check(np.max(abs(reference['u']-equilibrium))<1e-9,'Independent full-gravity nonlinear equilibrium')
    # Compare spectra directly: no native stiffness/mass enters the reference.
    frequencies=np.array([m['frequency_hz'] for m in modal['modes']]);err=float(np.max(abs(reference['frequencies'][:len(frequencies)]-frequencies)/frequencies));check(err<1e-8,'Independent loaded frequencies');metrics['frequency_relative_error']=err
    p=read_record(root,'projection-u10')['result'];before=json.dumps(native,sort_keys=True);enhanced,recovery=recover(scene,native,p);check(json.dumps(native,sort_keys=True)==before,'Recovery preserves native result');check(all('raw_energy_end_stress_pa' in m for s in enhanced['samples'] for m in s['members']),'Raw stress retained')
    # Fixed-fixed beam: zero homogeneous displacement, exact uniform-load bubble.
    q=-7.;L=3.;A=.02;S=.001
    peak,station,end=polynomial_extrema([0,0],[q*L*L/12,-q*L*L/2,q*L*L/2],A,S)
    check(abs(peak-abs(q)*L*L/(12*S))<1e-10 and station in (0.,1.),'Exact fixed-fixed gravity root stress');check(abs(end-peak)<1e-10,'Exact end recovery')
    fixture=dict(nodes=[dict(id='a',x_m=0.,y_m=0.),dict(id='b',x_m=L,y_m=0.)],members=[dict(id='beam-e1',node_a='a',node_b='b',section='s')],sections=[dict(id='s',width_m=.2,height_m=.1)])
    fixed=dict(samples=[dict(members=[dict(id='beam-e1',end_moment_nm=[0.,0.],axial_force_n=0.,max_end_stress_pa=0.)])]);load=dict(members=[dict(id='beam-e1',local_equivalent_gravity=[0.,q*L/2,q*L*L/12,0.,q*L/2,-q*L*L/12])])
    corrected,_=recover(fixture,fixed,load);stress=corrected['samples'][0]['members'][0]['gravity_enhanced_section_stress_pa'];check(abs(stress-abs(q)*L*L/(12*(.2*.1**2/6)))<1e-8,'Recovery adapter exact clamped-beam load particular')
    fixed['samples'][0]['members'][0].update(end_moment_nm=[2.,3.],axial_force_n=1.,max_end_stress_pa=1/(.2*.1)+3/(.2*.1**2/6));load['members'][0]['local_equivalent_gravity']=[0.]*6;corrected,_=recover(fixture,fixed,load);check(abs(corrected['samples'][0]['members'][0]['gravity_enhanced_section_stress_pa']-fixed['samples'][0]['members'][0]['max_end_stress_pa'])<1e-10,'Zero gravity recovers native homogeneous stress')
    peak,station,end=polynomial_extrema([0,0],[0,4,-4],1,1);check(abs(peak-1)<1e-14 and station==.5 and end==0,'Interior section maximum')
    for _ in range(100):
        n=rng.normal(size=2);m=rng.normal(size=3);peak,station,end=polynomial_extrema(n,m,1,1);x=np.linspace(0,1,10001);dense=max(np.max(abs(n[0]+n[1]*x+side*(m[0]+m[1]*x+m[2]*x*x))) for side in (-1,1));check(peak>=dense-1e-13 and peak-dense<1e-7,'Independent dense section envelope')
    if trajectory:
        ref=Reference(scene,request['masses'],request['excitation']);histories=[]
        for dt in (.001,.0005):
            history,iterations=ref.integrate(dt);histories.append(history[::round(.005/dt)]);metrics[f'gauss_{dt}_iterations']=iterations
        actual=np.zeros((len(native['samples']),len(order)));actual[:,order]=np.array([s['total_u'] for s in native['samples']]);indices=[3*i+j for i in range(len(scene['nodes'])) for j in (0,1)];scale=np.max(abs(histories[-1][:,indices]-reference['u'][indices]));difference=float(np.max(abs(actual[:,indices]-histories[-1][:,indices]))/scale);refinement=float(np.max(abs(histories[0][:,indices]-histories[1][:,indices]))/scale)
        check(difference<.001,'Independent Gauss/native trajectory');check(refinement<.0001,'Independent Gauss refinement');metrics.update(native_gauss_motion_relative=difference,gauss_refinement_relative=refinement)
    return dict(checks=checks,metrics=metrics)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('workspace',type=Path);p.add_argument('--gravity-native',type=Path);p.add_argument('--trajectory',action='store_true');a=p.parse_args();print(json.dumps(run(a.workspace,a.gravity_native,a.trajectory),indent=2))
