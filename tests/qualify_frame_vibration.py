"""Frozen intact finite-rotation mass/frequency/energy qualification."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import subprocess
import frame_vibration_reference as ref


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--probe',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--example',type=Path)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    raw=Path(__file__).with_name('frame_vibration_contract.json').read_bytes()
    c=json.loads(raw);matrix,tol=c['matrix'],c['tolerances']
    checks,failures,operators,histories=0,[],[],[]

    def check(ok,label):
        nonlocal checks
        checks+=1
        if not ok and len(failures)<80:failures.append(label)

    def near(x,y,absolute,relative,label):
        check(abs(x-y)<=absolute+relative*abs(y),f'{label}: {x:.12g} vs {y:.12g}')

    def run(mode,support,n,dt=.001,alpha=0,ticks=1,angle=0,extra=0,rho=7850,load=None):
        command=[str(a.probe),mode,support,str(n),str(dt),str(alpha),str(ticks),str(angle),str(extra),str(rho)]
        result=subprocess.run(command,input=' '.join(str(v) for v in load) if load else '',text=True,capture_output=True,timeout=120)
        check(result.returncode==0,'probe '+str(command[1:])+': '+result.stderr)
        return json.loads(result.stdout) if not result.returncode else None

    configs=[(s,n,0,0,7850) for s,n in itertools.product(matrix['supports'],matrix['members'])]
    configs += [('cantilever',8,matrix['rotation_rad'],0,7850),('cantilever',8,0,1,7850),('cantilever',8,0,0,15700)]
    for support,n,angle,extra,rho in configs:
        r=run('operators',support,n,angle=angle,extra=extra,rho=rho)
        if r is None:continue
        K,mass=ref.operators(n,rho,extra,angle)
        for i in range(len(K)):
            for j in range(len(K)):
                near(r['stiffness'][i][j],K[i][j],tol['stiffness_absolute'],tol['matrix_relative'],'elastic Hessian')
                near(r['mass'][i][j],mass[i] if i==j else 0,tol['mass_absolute'],tol['matrix_relative'],'diagonal inertia')
        translation=sum(r['mass'][3*i][3*i] for i in range(n+1))
        near(translation,rho*ref.elastic.A*ref.elastic.L+extra,0,tol['rigid_translation_relative'],'total rigid translation mass')
        # Rigid spin about reference root, plus the nodal angular velocities.
        v=[]
        for i in range(n+1):
            x=ref.elastic.L*i/n;v.extend([-x*math.sin(angle),x*math.cos(angle),1])
        J=sum(v[i]*sum(m*vj for m,vj in zip(row,v)) for i,row in enumerate(r['mass']))
        exact=rho*ref.elastic.A*ref.elastic.L**3/3+rho*ref.elastic.I*ref.elastic.L+extra*ref.elastic.L**2
        discrete=exact+rho*(ref.elastic.inertia(16)-ref.elastic.I)*ref.elastic.L+rho*ref.elastic.A*ref.elastic.L**3*(13/70)/n**2
        near(J,discrete,0,tol['discrete_rotational_energy_relative'],'rigid rotation admitted approximation')
        if n==8:check(abs(J/exact-1)<=tol['finest_rigid_rotation_continuum_relative'],'finest rigid rotation physical error')
        w,phi=ref.first_mode(n,support,rho,extra)
        if not angle:
            free=ref.elastic.free_indices(n,support)
            internal=[sum(K[i][j]*phi[j] for j in range(len(K))) for i in free]
            error=max(abs(x-w*w*mass[i]*phi[i]) for i,x in zip(free,internal))/max(abs(x) for x in internal)
            check(error<=tol['eigen_residual_relative'],'independent eigenpair residual')
        physical=ref.continuum(support,rho)
        if n==8 and not extra:check(abs(w/physical-1)<=tol['finest_frequency_continuum_relative'],'finest frequency physical reference')
        operators.append(dict(support=support,members=n,angle=angle,added_tip_kg=extra,rho=rho,mass_kg=translation,rigid_J_kg_m2=J,physical_rigid_J=exact,frequency_hz=w/(2*math.pi),continuum_hz=physical/(2*math.pi) if not extra else None,frequency_relative_error=w/physical-1 if not extra else None))
    # Density/added-mass sensitivities use identical stiffness, not a fitted EI.
    base=next(v for v in operators if v['support']=='cantilever' and v['members']==8 and v['rho']==7850 and not v['angle'] and not v['added_tip_kg'])
    doubled=next(v for v in operators if v['rho']==15700)
    near(doubled['frequency_hz'],base['frequency_hz']/math.sqrt(2),1e-10,1e-10,'density frequency scaling')
    added=next(v for v in operators if v['added_tip_kg'])
    check(added['frequency_hz']<base['frequency_hz'],'added mass reduces frequency')

    history_configs=[(s,dt,alpha,0) for s,dt,alpha in itertools.product(matrix['supports'],matrix['timesteps_s'],matrix['damping_alpha_per_s'])]
    history_configs.append(('cantilever',.0005,8,matrix['rotation_rad']))
    if a.example:
        example=json.loads(a.example.read_text())
        assert example['schema']=='structural_sim_vibration_qualification_recipe_v1'
        assert example['members']==8 and example['density_kg_m3']==7850 and example['seed_peak_lateral_m']==matrix['seed_peak_lateral_m']
        for key in ['length_m','width_m','height_m','density_kg_m3']:
            assert example[key]==c['physical'][key]
        assert example['duration_s']==matrix['duration_s'] and example['dt_s'] in matrix['timesteps_s']
        assert example['alpha_m_per_s'] in matrix['damping_alpha_per_s'] and example['reference_rotation_rad'] in (0,matrix['rotation_rad'])
        history_configs=[(example['support'],example['dt_s'],example['alpha_m_per_s'],example['reference_rotation_rad'])]
    for support,dt,alpha,angle in history_configs:
        n=8;w,phi=ref.first_mode(n,support);K,mass=ref.operators(n)
        amplitude=matrix['seed_peak_lateral_m'];load=[sum(k*v*amplitude for k,v in zip(row,phi)) if i in ref.elastic.free_indices(n,support) else 0. for i,row in enumerate(K)]
        if angle:
            for i in range(n+1):
                x,y=load[3*i:3*i+2];load[3*i]=math.cos(angle)*x-math.sin(angle)*y;load[3*i+1]=math.sin(angle)*x+math.cos(angle)*y
        ticks=round(matrix['duration_s']/dt)
        r=run('history',support,n,dt,alpha,ticks,angle,load=load)
        if r is None:continue
        name=f'{support}-dt{dt}-alpha{alpha}-r{angle}'
        norm=sum(m*v*v for m,v in zip(mass,phi))
        coordinates=[];normalized_energy=[];max_vector_error=0
        for frame in r['frames']:
            u=frame['displacement'].copy()
            if angle:
                for i in range(n+1):
                    x,y=u[3*i:3*i+2];u[3*i]=math.cos(angle)*x+math.sin(angle)*y;u[3*i+1]=-math.sin(angle)*x+math.cos(angle)*y
            q=sum(m*v*x for m,v,x in zip(mass,phi,u))/norm;coordinates.append(q)
            check(frame['plastic']==0,'elastic-only history')
            check(frame['tick']*dt==frame['time_s'],'tick physical time')
            normalized_energy.append((frame['elastic_j']+frame['kinetic_j'])/r['frames'][0]['initial_j'])
        q0=coordinates[0];scalar=ref.newmark(w,alpha,dt,ticks,q0);initial=r['frames'][0]['initial_j']
        check(initial>0,'positive initial energy')
        error=max(abs(q-ref.analytic(w,alpha,i*dt,q0))/abs(q0) for i,q in enumerate(coordinates))
        for frame,q,expected in zip(r['frames'],coordinates,scalar):
            check(abs(q-expected[0])<=tol['history_absolute_m']+tol['history_normalized_absolute']*abs(q0),'native/modal Newmark')
            u=frame['displacement'].copy()
            if angle:
                for i in range(n+1):
                    x,y=u[3*i:3*i+2];u[3*i]=math.cos(angle)*x+math.sin(angle)*y;u[3*i+1]=-math.sin(angle)*x+math.cos(angle)*y
            for x,shape in zip(u,phi):
                difference=abs(x-shape*expected[0]);max_vector_error=max(max_vector_error,difference/abs(q0))
                check(difference<=tol['history_absolute_m']+tol['history_normalized_absolute']*abs(q0),'full displacement/rotation Newmark history')
            expected_kinetic=sum(m*v*v/2 for m,v in zip(mass,frame['velocity']))
            near(frame['kinetic_j'],expected_kinetic,tol['mass_absolute'],tol['matrix_relative'],'kinetic energy from independent inertia')
            check(abs(frame['energy_balance_j'])<=tol['energy_absolute_j']+tol['undamped_energy_over_initial']*initial,'energy ledger over physical initial energy')
        if alpha==0:
            check(max(abs(e-1) for e in normalized_energy)<=tol['undamped_energy_over_initial']+tol['energy_absolute_j']/initial,'undamped total energy')
        else:
            check(all(b<=a0+tol['damped_energy_increase_over_initial']+tol['energy_absolute_j']/initial for a0,b in zip(normalized_energy,normalized_energy[1:])),'passive decay')
            check(normalized_energy[-1]<.05,'measurable damped decay')
        if dt==min(matrix['timesteps_s']):check(error<=tol['finest_analytical_history_normalized'],'finest analytical oscillator history')
        crossings=[]
        for i,(x,y) in enumerate(zip(coordinates,coordinates[1:])):
            if x>0>=y:crossings.append(dt*(i+x/(x-y)))
        measured=2*math.pi/(crossings[1]-crossings[0]) if len(crossings)>1 else None
        check(measured is not None,'two cycles measurable')
        expected_w=math.sqrt(w*w-alpha*alpha/4)
        if measured:check(abs(measured/expected_w-1)<=tol['history_normalized_absolute'],'measured natural/damped frequency')
        histories.append(dict(support=support,dt_s=dt,alpha=alpha,angle=angle,analytical_normalized_error=error,full_displacement_normalized_error=max_vector_error,energy_max_relative_defect=max(abs(e-1) for e in normalized_energy) if not alpha else None,final_energy_fraction=normalized_energy[-1],frequency_hz=measured/(2*math.pi) if measured else None))
        # Keep downsampled inspection histories and compact metadata, not all
        # material-point payloads or unnecessary intermediate native output.
        stride=max(1,ticks//100);selected=[frame for frame in r['frames'] if frame['tick']%stride==0 or frame['tick']==ticks]
        (a.output/(name+'.json')).write_text(json.dumps(dict(frames=selected),separators=(',',':'))+'\n')
    if not a.example:
        for support,alpha in itertools.product(matrix['supports'],matrix['damping_alpha_per_s']):
            errors=[next(h['analytical_normalized_error'] for h in histories if h['support']==support and h['alpha']==alpha and h['dt_s']==dt and not h['angle']) for dt in matrix['timesteps_s']]
            for coarse,fine in zip(errors,errors[1:]):check(fine<=tol['timestep_refinement_ratio_max']*coarse+tol['timestep_refinement_floor'],'timestep refinement '+support)
        n=8;w,phi=ref.first_mode(n,'cantilever');K,_=ref.operators(n);free=ref.elastic.free_indices(n,'cantilever');load=[sum(k*v*matrix['seed_peak_lateral_m'] for k,v in zip(row,phi)) if i in free else 0 for i,row in enumerate(K)]
        rollback=run('rollback','cantilever',8,.0005,0,10,load=load)
        check(rollback is not None and rollback['cancellations']==4,'public owner cancellation/rollback')
    else:rollback=None
    result=dict(status='failed' if failures else 'passed',checks=checks,failures=failures,contract_sha256=hashlib.sha256(raw).hexdigest(),operators=operators,histories=histories,rollback=rollback,capability_boundary=c['capability_boundary'])
    (a.output/'qualification.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(dict(status=result['status'],checks=checks,failures=failures)))
    return bool(failures)


if __name__=='__main__':raise SystemExit(main())
