"""Independent operators, nonlinear fields, continuous trajectory and convergence."""
import argparse,json,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from nonlinear_braced_assembly import read_record
from nonlinear_assembly_reference import Reference,evaluate,pulse
from frame_connections_reference import native_expansion
p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args();args.output.mkdir(parents=True,exist_ok=False)
checks=0;metrics={};start=time.monotonic()
def check(v,label):
    global checks
    checks+=1
    if not v:raise AssertionError(label)
def relative(a,b):return float(np.linalg.norm(np.asarray(a)-b)/max(np.linalg.norm(b),1e-20))
def full(result,sample,key):
    nodes={v['id']:i for i,v in enumerate(scene['nodes'])};out=np.zeros(len(nodes)*3)
    for dof,value in zip(result['full_order'],sample[key]):out[3*nodes[dof['id']]+dof['component']]=value
    return out
for case in ('braced-small','braced-full','braced-large','unbraced-large'):
    record=read_record(args.workspace,case+'-250us');scene=json.loads(record['model_text']);request=json.loads(record['request_text']);result=record['result'];reference=Reference(scene,request['masses'],request['excitation']);base=reference.base;T=native_expansion(result,scene)
    check(result['status']=='completed' and result['completed_ticks']==2000,'Completed trajectory')
    check(relative(np.array(result['mass']).reshape(T.shape[1],-1),T.T@base['M']@T)<1e-11,'Independent quadrature mass')
    check(relative(np.array(result['stiffness']).reshape(T.shape[1],-1),T.T@base['K']@T)<1e-10,'Independent loaded AD tangent')
    check(relative(full(result,dict(eq=result['equilibrium_u']),'eq'),base['u'])<1e-8,'Independent held equilibrium')
    selected=[result['samples'][i] for i in (0,13,24,48,75,100)]
    for sample in selected:
        u=full(result,sample,'total_u');energy,g,K=evaluate(scene,u);check(relative(full(result,sample,'elastic'),g)<2e-9,'Independent Jet force at nonlinear state')
        q=reference.phi.T@base['M']@(u-base['u']);check(relative(reference.gradient(q),reference.phi.T@g)<2e-8,'Complex-step gradient vs independent Jet')
        check(abs(energy-sample['strain_energy_j'])<1e-9*max(1,abs(energy)),'Independent nonlinear energy')
        v=T@sample['v'];acc=T@sample['a'];inertia=base['M']@acc;damping=base['M']@v
        check(relative(full(result,sample,'inertial'),inertia)<1e-9 if np.linalg.norm(inertia)>1e-15 else np.linalg.norm(full(result,sample,'inertial'))<1e-14,'Full consistent inertia')
        check(relative(full(result,sample,'damping'),damping)<1e-9 if np.linalg.norm(damping)>1e-15 else np.linalg.norm(full(result,sample,'damping'))<1e-14,'Full damping')
        check(max(abs(base['Z'].T@full(result,sample,'constraint')))<2e-6,'Constraint projected balance')
        check(sample['force_residual_n']<=1e-6 and sample['moment_residual_nm']<=1e-6,'Separate residual units')
        check(np.min(np.linalg.eigvalsh(base['Z'].T@K@base['Z']))>0,'Positive current structural tangent')
        field_energy=sum(e['energy_j'] for e in sample['members'])+sum(e['energy_j'] for e in sample['connections']);check(abs(field_energy-energy)<1e-9*max(1,abs(energy)),'Recovered energy closure')
        nodes={v['id']:(i,v) for i,v in enumerate(scene['nodes'])};sections={s['id']:s for s in scene['sections']};materials={m['id']:m for m in scene['materials']}
        for member,field in zip(scene['members'],sample['members']):
            a,na=nodes[member['node_a']];b,nb=nodes[member['node_b']];rx=nb['x_m']-na['x_m'];ry=nb['y_m']-na['y_m'];L=np.hypot(rx,ry);dx=u[3*b]-u[3*a];dy=u[3*b+1]-u[3*a+1];l=np.hypot(rx+dx,ry+dy);phi=np.arctan2(rx*(ry+dy)-ry*(rx+dx),rx*(rx+dx)+ry*(ry+dy));ext=(2*(rx*dx+ry*dy)+dx*dx+dy*dy)/(l+L);rot=np.array([u[3*a+2],u[3*b+2]])-phi;s=sections[member['section']];E=materials[member['material']]['youngs_modulus_pa'];A=s['width_m']*s['height_m'];I=A*s['height_m']**2/12;mom=E*I/L*np.array([[4,2],[2,4]])@rot;stress=abs(E*ext/L)+max(abs(mom))*s['height_m']/(2*I)
            check(abs(field['axial_force_n']-E*A*ext/L)<1e-7*max(1,abs(E*A*ext/L)),'Member axial force')
            check(np.linalg.norm(field['end_moment_nm']-mom)<1e-9*max(1,np.linalg.norm(mom)),'Current basic moments')
            check(abs(field['max_end_stress_pa']-stress)<1e-8*max(1,stress),'Elastic end stress')
        for joint,field in zip(scene['connections'],sample['connections']):
            a=3*nodes[joint['node_a']][0];b=3*nodes[joint['node_b']][0]
            for j in range(3):
                if not joint['dof_mask']&(1<<j):continue
                delta=u[b+j]-u[a+j];check(abs(field['delta'][j]-delta)<1e-12,'Joint relative field')
                if joint['kind']=='elastic':check(abs(field['force'][j]-joint['stiffness'][j]*delta)<1e-8*max(1,abs(field['force'][j])),'Joint force field')
                else:check(abs(delta)<1e-12,'Exact tie compatibility')
    if case.endswith('large'):
        coarse,it1=reference.integrate(.001);fine,it2=reference.integrate(.0005);times=np.arange(101)*.005;truth=fine[::10];check(len(truth)==101,'Reference sample alignment')
        translations=np.array([j for j in range(len(base['u'])) if j%3<2]);peak=np.max(abs(truth[:,translations]-base['u'][translations]));reference_error=float(np.max(abs(coarse[::5,translations]-truth[:,translations]))/peak)
        check(reference_error<2e-5,'Independent fourth-order time refinement')
        errors=[];defects=[]
        for us in (1000,500,250):
            r=read_record(args.workspace,case+'-'+str(us)+'us')['result'];native=np.array([T@np.array(s['u'])+base['u'] for s in r['samples']]);error=float(np.max(abs(native[:,translations]-truth[:,translations]))/peak);errors.append(error);defects.append(r['maximum_energy_defect_j'])
        check(errors[-1]<.002,'Finest whole-trajectory translation error below0.2percent')
        check(errors[1]<.4*errors[0] and errors[2]<.4*errors[1],'Second-order Newmark trajectory convergence')
        check(defects[1]<.4*defects[0] and defects[2]<.4*defects[1],'Nonlinear energy-defect refinement')
        # Linearized full modal pulse, same held equilibrium and damping.
        # Independent linear comparison uses Gauss with a frozen gradient.
        saved=reference.gradient;reference.gradient=lambda q:reference.held+reference.lam*q
        linear,_=reference.integrate(.0005);reference.gradient=saved
        nonlinear_difference=float(np.max(abs(linear[::10,translations]-truth[:,translations]))/peak)
        where=np.unravel_index(np.argmax(abs(linear[::10,translations]-truth[:,translations])),(101,len(translations)));coordinate=int(translations[where[1]])
        metrics[case]=dict(trajectory_relative_errors=errors,reference_refinement_relative_error=reference_error,energy_defects_j=defects,nonlinear_vs_tangent_relative_difference=nonlinear_difference,largest_tangent_difference=dict(time_s=float(times[where[0]]),node=scene['nodes'][coordinate//3]['id'],component=coordinate%3),reference_maximum_iterations=max(it1,it2),peak_translation_m=peak)
        print(case,metrics[case],flush=True)
    else:
        saved=reference.gradient;reference.gradient=lambda q:reference.held+reference.lam*q
        linear,_=reference.integrate(.0005);reference.gradient=saved
        native=np.array([T@np.array(s['u'])+base['u'] for s in result['samples']]);peak=result['peak_incremental_translation_m'];difference=float(np.max(abs(native-linear[::10]))/peak)
        if case=='braced-small':check(difference<.001,'Small-amplitude limit agrees with tangent motion')
        metrics[case]=dict(peak_translation_m=peak,energy_defect_j=result['maximum_energy_defect_j'],native_vs_tangent_relative_difference=difference)
out=dict(passed=True,checks=checks,metrics=metrics,elapsed_s=time.monotonic()-start,reference='Independent quadrature/SVD/Jet equilibrium; complex-step scalar energy gradient; all-mode fourth-order Gauss collocation vs native nonlinear Newmark')
(args.output/'result.json').write_text(json.dumps(out,indent=2));print('Passed',checks,flush=True)
