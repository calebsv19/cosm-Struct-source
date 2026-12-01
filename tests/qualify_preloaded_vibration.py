"""Frozen held/released-load separation, frequency softening and energy."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import subprocess
import preloaded_vibration_reference as ref


def main():
    p=argparse.ArgumentParser();p.add_argument('--probe',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--example',type=Path);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    raw=Path(__file__).with_name('preloaded_vibration_contract.json').read_bytes();c=json.loads(raw);matrix,tol=c['matrix'],c['tolerances'];checks,failures,operators,histories=0,[],[],[]

    def check(ok,label):
        nonlocal checks
        checks+=1
        if not ok and len(failures)<100:failures.append(label)

    def near(x,y,absolute,relative,label):check(abs(x-y)<=absolute+relative*abs(y),f'{label}: {x:.12g} vs {y:.12g}')

    def run(mode,support,n,P,dt=.0005,alpha=0,ticks=1,angle=0,released=None):
        cmd=[str(a.probe),mode,support,str(n),str(P),str(dt),str(alpha),str(ticks),str(angle)]
        r=subprocess.run(cmd,input=' '.join(str(v) for v in released) if released is not None else '',capture_output=True,text=True,timeout=120)
        check(r.returncode==0,'probe '+str(cmd[1:])+': '+r.stderr)
        return json.loads(r.stdout) if not r.returncode else None

    def equilibrium(r,n,P,angle):
        want=ref.equilibrium(n,P,angle);base=r['equilibrium']
        for x,y in zip(base['displacement'],want):near(x,y,tol['equilibrium_displacement_m'],0,'held equilibrium')
        check(base['lambda']>1e-10 and base['plastic']==0,'stable elastic held state')
        check(base['kinetic_j']==0 and base['tick']==0,'zero initial held velocity/time')
        for j in [0,1]:near(sum(base['applied'][j::3])+sum(base['reaction'][j::3]),0,tol['equilibrium_balance_n_nm'],0,'static reaction balance')

    for support,n,f in itertools.product(matrix['supports'],matrix['members'],matrix['euler_preload_factors']):
        P=f*ref.elastic.euler(support);r=run('operators',support,n,P)
        if r is None:continue
        equilibrium(r,n,P,0);K,mass=ref.operators(n,support,P)
        for i,row in enumerate(K):
            for j,want in enumerate(row):
                near(r['stiffness'][i][j],want,tol['stiffness_absolute'],tol['matrix_relative'],'preloaded elastic Hessian')
                near(r['mass'][i][j],mass[i] if i==j else 0,tol['mass_absolute'],tol['matrix_relative'],'reference inertia unchanged')
        w,phi=ref.first_mode(n,support,P);free=ref.elastic.free_indices(n,support);force=[sum(x*y for x,y in zip(K[i],phi)) for i in free];error=max(abs(v-w*w*mass[i]*phi[i]) for i,v in zip(free,force))/max(abs(v) for v in force)
        check(error<=tol['eigen_residual_relative'],'independent generalized eigenpair')
        physical=ref.pinned_continuum(P) if support=='pinned' else None
        if n==8 and physical:near(w,physical,0,tol['finest_pinned_continuum_frequency_relative'],'pinned continuum softening')
        operators.append(dict(support=support,members=n,preload_factor=f,compression_n=P,frequency_hz=w/(2*math.pi),pinned_continuum_hz=physical/(2*math.pi) if physical else None,physical_relative_error=w/physical-1 if physical else None))
    for support,n in itertools.product(matrix['supports'],matrix['members']):
        frequencies=[v['frequency_hz'] for v in operators if v['support']==support and v['members']==n]
        check(len(frequencies)==4 and all(y<x for x,y in zip(frequencies,frequencies[1:])),'monotonic frequency softening')
    configs=[(s,f,dt,0,0) for s,f,dt in itertools.product(matrix['supports'],matrix['history_preloads'],matrix['timesteps_s'])]
    configs += [(s,.5,dt,8,0) for s,dt in itertools.product(matrix['supports'],matrix['timesteps_s'])]
    configs.append(('cantilever',.5,.0005,0,matrix['rotated_cantilever_rad']))
    if a.example:
        e=json.loads(a.example.read_text());assert e['schema']=='structural_sim_preloaded_vibration_qualification_recipe_v1'
        assert e['members']==8 and e['preload_factor_of_euler'] in matrix['history_preloads']
        assert e['dt_s'] in matrix['timesteps_s'] and e['duration_s']==matrix['duration_s'] and e['seed_peak_lateral_m']==matrix['seed_peak_lateral_m']
        chosen=(e['support'],e['preload_factor_of_euler'],e['dt_s'],e['alpha_m_per_s'],0)
        assert chosen in configs,'Example must select an already qualified matrix case'
        configs=[chosen]
    for support,f,dt,alpha,angle in configs:
        n=8;P=f*ref.elastic.euler(support);w,phi=ref.first_mode(n,support,P);K,mass=ref.operators(n,support,P);free=ref.elastic.free_indices(n,support);amp=matrix['seed_peak_lateral_m'];released=[sum(x*y*amp for x,y in zip(row,phi)) if i in free else 0 for i,row in enumerate(K)]
        if angle:
            for i in range(n+1):
                x,y=released[3*i:3*i+2];released[3*i]=math.cos(angle)*x-math.sin(angle)*y;released[3*i+1]=math.sin(angle)*x+math.cos(angle)*y
        ticks=round(matrix['duration_s']/dt);r=run('history',support,n,P,dt,alpha,ticks,angle,released)
        if r is None:continue
        equilibrium(r,n,P,angle);base=r['equilibrium'];held=r['held_load'];norm=sum(m*x*x for m,x in zip(mass,phi));coords=[];potentials=[];mechanical=[];relative_vectors=[]
        for frame in r['frames']:
            check(frame['applied']==held,'held-only applied load; seed removed')
            check(frame['lambda']>1e-10 and frame['plastic']==0,'stable elastic motion')
            check(frame['time_s']==frame['tick']*dt,'physical tick time')
            du=[x-y for x,y in zip(frame['displacement'],base['displacement'])]
            potential=frame['elastic_j']-base['elastic_j']-sum(F*x for F,x in zip(held,du));potentials.append(potential);mechanical.append(potential+frame['kinetic_j'])
            if angle:
                for i in range(n+1):
                    x,y=du[3*i:3*i+2];du[3*i]=math.cos(angle)*x+math.sin(angle)*y;du[3*i+1]=-math.sin(angle)*x+math.cos(angle)*y
            relative_vectors.append(du);coords.append(sum(m*v*x for m,v,x in zip(mass,phi,du))/norm)
            kinetic=sum(m*v*v/2 for m,v in zip(mass,frame['velocity']));near(frame['kinetic_j'],kinetic,tol['mass_absolute'],tol['matrix_relative'],'independent kinetic energy')
            if frame['tick']:
                work=sum(F*(x-y) for F,x,y in zip(held,frame['displacement'],r['frames'][0]['displacement']));near(frame['external_work_j'],work,tol['constant_load_work_absolute_j'],tol['constant_load_work_relative'],'constant dead-load work')
            balance=[0.,0.,0.]
            for i in range(n+1):
                residual=[frame['applied'][3*i+j]+frame['reaction'][3*i+j]-frame['inertial'][3*i+j]-frame['damping'][3*i+j] for j in range(3)]
                x=ref.elastic.L*i/n*math.cos(angle)+frame['displacement'][3*i];y=ref.elastic.L*i/n*math.sin(angle)+frame['displacement'][3*i+1]
                balance[0]+=residual[0];balance[1]+=residual[1];balance[2]+=x*residual[1]-y*residual[0]+residual[2]
            check(max(abs(v) for v in balance)<=tol['equilibrium_balance_n_nm'],'dynamic force/moment balance including inertia/damping')
        initial=mechanical[0];q0=coords[0];check(initial>0,'positive incremental initial energy');near(initial,.5*w*w*norm*q0*q0,tol['energy_absolute_j'],tol['initial_modal_energy_relative'],'small-vibration energy scale')
        scalar=ref.vibration.newmark(w,alpha,dt,ticks,q0);max_shape=0;max_defect=0
        for frame,du,expected,E in zip(r['frames'],relative_vectors,scalar,mechanical):
            for x,v in zip(du,phi):
                difference=abs(x-v*expected[0]);max_shape=max(max_shape,difference/abs(q0));check(difference<=tol['history_absolute_m_rad']+tol['history_normalized_absolute']*abs(q0),'full preloaded Newmark history')
            defect=E+frame['damping_work_j']-initial;max_defect=max(max_defect,abs(defect)/initial)
            check(abs(defect)<=tol['energy_absolute_j']+tol['energy_over_initial_vibration']*initial,'incremental energy ledger')
            near(frame['energy_balance_j'],defect,tol['energy_absolute_j'],1e-7,'public versus independently referenced energy ledger')
        analytical=max(abs(q-ref.vibration.analytic(w,alpha,i*dt,q0))/abs(q0) for i,q in enumerate(coords))
        if dt==min(matrix['timesteps_s']):check(analytical<=tol['finest_analytical_history_normalized'],'finest analytical phase/history')
        if alpha:
            check(all(y<=x+tol['energy_absolute_j']+tol['damped_energy_increase_over_initial']*initial for x,y in zip(mechanical,mechanical[1:])),'incremental passive decay')
            check(mechanical[-1]/initial<=tol['damped_final_fraction_max'],'damped incremental final energy')
        crossings=[]
        for i,(x,y) in enumerate(zip(coords,coords[1:])):
            if x>0>=y:crossings.append(dt*(i+x/(x-y)))
        measured=2*math.pi/(crossings[1]-crossings[0]) if len(crossings)>1 else None
        check(measured is not None,'two measured downward crossings')
        if measured:near(measured,math.sqrt(w*w-alpha*alpha/4),0,tol['measured_frequency_relative'],'measured softening frequency')
        histories.append(dict(support=support,preload_factor=f,compression_n=P,dt_s=dt,alpha=alpha,angle=angle,discrete_frequency_hz=w/(2*math.pi),measured_frequency_hz=measured/(2*math.pi) if measured else None,initial_vibration_j=initial,stored_compression_j=base['elastic_j'],initial_energy_scale_ratio=base['elastic_j']/initial,analytical_normalized_error=analytical,shape_normalized_error=max_shape,energy_relative_defect=max_defect,final_energy_fraction=mechanical[-1]/initial))
        selected=[v for v in r['frames'] if v['tick']%max(1,ticks//100)==0 or v['tick']==ticks];saved=dict(r);saved['frames']=selected;(a.output/f'{support}-p{f}-dt{dt}-a{alpha}-r{angle}.json').write_text(json.dumps(saved,separators=(',',':'))+'\n')
    refusals=[];rollbacks=[]
    if not a.example:
        for support,alpha in itertools.product(matrix['supports'],[0,8]):
            for f in (matrix['history_preloads'] if not alpha else [.5]):
                errors=[next(v['analytical_normalized_error'] for v in histories if v['support']==support and v['preload_factor']==f and v['dt_s']==dt and v['alpha']==alpha and not v['angle']) for dt in matrix['timesteps_s']]
                check(errors[1]<=tol['timestep_refinement_ratio_max']*errors[0]+tol['timestep_refinement_floor'],'timestep refinement')
        for support,n in itertools.product(matrix['supports'],matrix['members']):
            bad=1.02*ref.elastic.critical(n,16,support);r=run('refusal',support,n,bad)
            if r:check(r['owner_unpublished'] and r['status']=='underconstrained' and ('Mechanism' in r['reason'] or 'Instability' in r['reason']),'actual instability refusal');refusals.append(dict(support=support,members=n,**r))
        for support in matrix['supports']:
            P=.75*ref.elastic.euler(support);r=run('stationary',support,8,P,ticks=100)
            if r:
                for frame in r['frames']:
                    check(frame['applied']==r['held_load'],'stationary hold force')
                    for x,y in zip(frame['displacement'],r['equilibrium']['displacement']):near(x,y,tol['equilibrium_displacement_m'],0,'stationary held equilibrium')
            P=.5*ref.elastic.euler(support);K,_=ref.operators(8,support,P);w,phi=ref.first_mode(8,support,P);free=ref.elastic.free_indices(8,support);load=[sum(x*y*matrix['seed_peak_lateral_m'] for x,y in zip(row,phi)) if i in free else 0 for i,row in enumerate(K)];r=run('rollback',support,8,P,ticks=10,released=load)
            if r:check(r['cancellations']==4 and r['state_points_output_atomic'] and r['retry_exact'] and r['held_load_preserved'],'preloaded cancellation/refusal atomicity');rollbacks.append(r)
    report=dict(status='failed' if failures else 'passed',checks=checks,failures=failures,contract_sha256=hashlib.sha256(raw).hexdigest(),operators=operators,histories=histories,refusals=refusals,rollbacks=rollbacks)
    (a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(status=report['status'],checks=checks,failures=failures)))
    return bool(failures)


if __name__=='__main__':raise SystemExit(main())
