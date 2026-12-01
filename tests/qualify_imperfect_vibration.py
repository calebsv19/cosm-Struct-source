"""Frozen imperfect-preload equilibrium, modal and trajectory qualification."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import subprocess
import imperfect_vibration_reference as ref
import imperfect_stability_reference as small
import preloaded_vibration_reference as perfect


def main():
    p=argparse.ArgumentParser();p.add_argument('--probe',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    raw=Path(__file__).with_name('imperfect_vibration_contract.json').read_bytes();c=json.loads(raw);m,t=c['matrix'],c['tolerances'];checks=0;failures=[];operators=[];histories=[];cache={};control={}

    def check(ok,label):
        nonlocal checks
        checks+=1
        if not ok and len(failures)<80:failures.append(label)

    def near(x,y,absolute,relative,label):check(abs(x-y)<=absolute+relative*abs(y),f'{label}: {x:.12g} vs {y:.12g}')

    def run(mode,s,n,amp,P,dt=.0005,alpha=0,ticks=1,angle=0,released=None):
        command=[str(a.probe),mode,s,str(n),str(P),str(dt),str(alpha),str(ticks),str(angle),str(amp)]
        result=subprocess.run(command,input=' '.join(str(x) for x in released) if released is not None else '',capture_output=True,text=True,timeout=120)
        check(result.returncode==0,'probe '+str(command[1:])+': '+result.stderr)
        return json.loads(result.stdout) if not result.returncode else None

    def reference(s,n,amp,f):
        key=s,n,amp,f
        if key not in cache:
            P=f*ref.beam.euler(s);u=ref.equilibrium(n,s,amp,P);U,g,K=ref.evaluate(n,s,amp,u);mass=ref.mass(n,s,amp);free=ref.beam.free_indices(n,s);w,phi=ref.first_mode(K,mass,free)
            cache[key]=u,U,K,mass,w,phi
        return cache[key]

    # Base operators, mirrored and rotated controls. Independent solve never consumes native state.
    configs=list(itertools.product(m['supports'],m['members'],m['imperfections_m'],m['euler_preload_factors']))
    configs=[(*v,0) for v in configs]+[(s,8,-.002,.5,0) for s in m['supports']]+[('cantilever',8,.002,.5,m['rotation_control_rad'])]
    for s,n,amp,f,angle in configs:
        P=f*ref.beam.euler(s);r=run('operators',s,n,amp,P,angle=angle)
        if r is None:continue
        u,U,K,mass,w,phi=reference(s,n,amp,f);native=r['equilibrium'];base=ref.rotate(native['displacement'],-angle);free=ref.beam.free_indices(n,s)
        for x,y in zip(base,u):near(x,y,t['equilibrium_absolute_m_rad'],t['equilibrium_relative'],'independent crooked equilibrium')
        check(native['plastic']==0 and native['lambda']>1e-10,'stable elastic preloaded equilibrium')
        check(native['applied']==ref.held(n,P,angle),'held equilibrium applied vector')
        _,g,Klocal=ref.evaluate(n,s,amp,base)
        _,_,Knative=ref.evaluate(n,s,amp,native['displacement'],angle)
        for i,row in enumerate(Knative):
            for j,want in enumerate(row):
                near(r['stiffness'][i][j],want,t['stiffness_absolute'],t['matrix_relative'],'independent AD tangent at native equilibrium')
                near(r['mass'][i][j],mass[i] if i==j else 0,t['mass_absolute'],t['matrix_relative'],'crooked reference-volume mass')
        wn,_=ref.first_mode(Klocal,mass,free);near(wn,w,0,t['native_reference_frequency_relative'],'native equilibrium modal frequency')
        load=ref.held(n,P);near(max(abs(g[i]-load[i]) for i in free),0,t['force_moment_balance_n_nm'],0,'native equilibrium residual in independent energy')
        force=[sum(x*y for x,y in zip(K[i],phi)) for i in free];eigenerror=max(abs(v-w*w*mass[i]*phi[i]) for i,v in zip(free,force))/max(abs(v) for v in force);check(eigenerror<=t['eigen_residual_relative'],'independent generalized eigenpair')
        _,gr,_=ref.evaluate(n,s,amp,u);check(max(abs(gr[i]-load[i]) for i in free)<=t['reference_residual_n_nm'],'independent reference equilibrium residual')
        if not angle and amp==.0002 and f:
            v=small.response(n,s,amp,P)
            for i in free:
                if i%3:near(u[i],v[i],2e-9,t['small_imperfection_static_relative'],'small-imperfection static limit')
        physical=perfect.pinned_continuum(P)/(2*math.pi) if s=='pinned' else None
        if n==8 and physical:near(w/(2*math.pi),physical,0,t['finest_pinned_continuum_relative'],'pinned physical limiting frequency')
        # Audit AD with independent central differences of scalar energy/gradient.
        if n==4 and amp==.002 and f==.5 and not angle:
            for j in [3*(n//2),3*(n//2)+1,3*(n//2)+2]:
                plus=u.copy();minus=u.copy();h=1e-7;plus[j]+=h;minus[j]-=h;Up,gp,_=ref.evaluate(n,s,amp,plus);Um,gm,_=ref.evaluate(n,s,amp,minus)
                near((Up-Um)/(2*h),gr[j],t['reference_fd_gradient_absolute'],0,'AD gradient finite-difference audit')
                for i in range(len(u)):near((gp[i]-gm[i])/(2*h),K[i][j],t['stiffness_absolute'],t['reference_fd_hessian_relative'],'AD Hessian finite-difference audit')
        row=dict(support=s,members=n,imperfection_m=amp,preload_factor=f,angle=angle,frequency_hz=w/(2*math.pi),native_equilibrium_frequency_hz=wn/(2*math.pi),pinned_continuum_hz=physical,physical_relative_error=w/(2*math.pi*physical)-1 if physical else None,maximum_added_deflection_m=max(abs(u[3*i+1]) for i in range(n+1)),eigen_residual_relative=eigenerror)
        operators.append(row);control[s,n,amp,f,angle]=r
    for s,n,amp in itertools.product(m['supports'],m['members'],m['imperfections_m']):
        freq=[v['frequency_hz'] for v in operators if (v['support'],v['members'],v['imperfection_m'],v['angle'])==(s,n,amp,0)]
        check(len(freq)==4 and all(y<x for x,y in zip(freq,freq[1:])),'monotonic crooked-column frequency softening')
    for s in m['supports']:
        arow=next(v for v in operators if (v['support'],v['members'],v['imperfection_m'],v['preload_factor'],v['angle'])==(s,8,.002,.5,0));brow=next(v for v in operators if (v['support'],v['imperfection_m'])==(s,-.002));near(arow['frequency_hz'],brow['frequency_hz'],0,t['mirror_frequency_relative'],'mirror eigenfrequency')
        ua=control[s,8,.002,.5,0]['equilibrium']['displacement'];ub=control[s,8,-.002,.5,0]['equilibrium']['displacement']
        for i,(x,y) in enumerate(zip(ua,ub)):near(x,y if i%3==0 else -y,t['mirror_displacement_absolute'],0,'mirror equilibrium')
    rotated=control['cantilever',8,.002,.5,m['rotation_control_rad']]['equilibrium']['displacement'];normal=control['cantilever',8,.002,.5,0]['equilibrium']['displacement']
    for x,y in zip(rotated,ref.rotate(normal,m['rotation_control_rad'])):near(x,y,t['rotation_absolute_m_rad'],0,'rotated equilibrium')
    configs=[(s,amp,f,dt,0,0) for s,amp,f,dt in itertools.product(m['supports'],m['imperfections_m'],m['history_preloads'],m['timesteps_s'])]
    configs += [(s,.002,.5,dt,8,0) for s,dt in itertools.product(m['supports'],m['timesteps_s'])]+[(s,-.002,.5,.00025,0,0) for s in m['supports']]+[('cantilever',.002,.5,.00025,0,m['rotation_control_rad'])]
    for s,amp,f,dt,alpha,angle in configs:
        n=8;P=f*ref.beam.euler(s);u,U,K,mass,w,phi=reference(s,n,amp,f);free=ref.beam.free_indices(n,s);scale=m['seed_peak_lateral_m']*(1 if amp>0 else -1);released=[sum(x*y*scale for x,y in zip(row,phi)) if i in free else 0 for i,row in enumerate(K)];released=ref.rotate(released,angle);ticks=round(m['duration_s']/dt)
        r=run('history',s,n,amp,P,dt,alpha,ticks,angle,released)
        if r is None:continue
        base=r['equilibrium'];held=r['held_load'];norm=sum(v*x*x for v,x in zip(mass,phi));coords=[];vectors=[];mechanical=[]
        for frame in r['frames']:
            check(frame['applied']==held,'held-only load throughout imperfect vibration')
            check(frame['plastic']==0 and frame['lambda']>1e-10,'stable elastic crooked motion')
            check(frame['time_s']==frame['tick']*dt,'physical tick time')
            du=[x-y for x,y in zip(frame['displacement'],base['displacement'])];potential=frame['elastic_j']-base['elastic_j']-sum(F*x for F,x in zip(held,du));mechanical.append(potential+frame['kinetic_j']);du=ref.rotate(du,-angle);vectors.append(du);coords.append(sum(v*x*y for v,x,y in zip(mass,phi,du))/norm)
            near(frame['kinetic_j'],sum(v*x*x/2 for v,x in zip(mass,frame['velocity'])),t['mass_absolute'],t['matrix_relative'],'independent kinetic energy')
            if frame['tick']:near(frame['external_work_j'],sum(F*(x-y) for F,x,y in zip(held,frame['displacement'],r['frames'][0]['displacement'])),t['constant_load_work_absolute_j'],t['constant_load_work_relative'],'held dead-load work')
            balance=[0.,0.,0.];xy=ref.geometry(n,s,amp,angle)
            for i in range(n+1):
                residual=[frame['applied'][3*i+j]+frame['reaction'][3*i+j]-frame['inertial'][3*i+j]-frame['damping'][3*i+j] for j in range(3)];x=xy[i][0]+frame['displacement'][3*i];y=xy[i][1]+frame['displacement'][3*i+1];balance[0]+=residual[0];balance[1]+=residual[1];balance[2]+=x*residual[1]-y*residual[0]+residual[2]
            check(max(abs(v) for v in balance)<=t['force_moment_balance_n_nm'],'dynamic global force/moment balance')
        initial=mechanical[0];q0=coords[0];check(initial>0,'positive incremental vibration energy');near(initial,.5*w*w*norm*q0*q0,t['energy_absolute_j'],t['initial_modal_energy_relative'],'independent initial modal energy');scalar=ref.vibration.newmark(w,alpha,dt,ticks,q0);shape=energy=0
        for frame,du,expected,E in zip(r['frames'],vectors,scalar,mechanical):
            for x,v in zip(du,phi):
                difference=abs(x-v*expected[0]);shape=max(shape,difference/abs(q0));check(difference<=t['history_absolute_m_rad']+t['history_normalized_absolute']*abs(q0),'full crooked discrete Newmark history')
            defect=E+frame['damping_work_j']-initial;energy=max(energy,abs(defect)/initial);check(abs(defect)<=t['energy_absolute_j']+t['energy_over_initial_vibration']*initial,'incremental energy ledger');near(frame['energy_balance_j'],defect,t['energy_absolute_j'],1e-7,'public incremental ledger')
        analytic=max(abs(q-ref.vibration.analytic(w,alpha,i*dt,q0))/abs(q0) for i,q in enumerate(coords))
        if dt==min(m['timesteps_s']):check(analytic<=t['finest_analytical_history_normalized'],'finest analytical history')
        if alpha:
            check(all(y<=x+t['energy_absolute_j']+t['damped_energy_increase_over_initial']*initial for x,y in zip(mechanical,mechanical[1:])),'passive incremental decay');check(mechanical[-1]/initial<=t['damped_final_fraction_max'],'damped final energy')
        cross=[dt*(i+x/(x-y)) for i,(x,y) in enumerate(zip(coords,coords[1:])) if x>0>=y];measured=2*math.pi/(cross[1]-cross[0]) if len(cross)>1 else None
        check(measured is not None,'two measured downward crossings')
        if measured:near(measured,math.sqrt(w*w-alpha*alpha/4),0,t['measured_frequency_relative'],'measured softened frequency')
        key=f'{s}-a{amp}-p{f}-dt{dt}-d{alpha}-r{angle}';histories.append(dict(key=key,support=s,imperfection_m=amp,preload_factor=f,dt_s=dt,alpha=alpha,angle=angle,frequency_hz=w/(2*math.pi),measured_frequency_hz=measured/(2*math.pi) if measured else None,analytical_normalized_error=analytic,shape_normalized_error=shape,energy_relative_defect=energy,initial_vibration_j=initial,stored_to_vibration_energy_ratio=base['elastic_j']/initial,final_energy_fraction=mechanical[-1]/initial))
        r['frames']=[v for v in r['frames'] if v['tick']%max(1,ticks//100)==0 or v['tick']==ticks];(a.output/(key+'.json')).write_text(json.dumps(r,separators=(',',':'))+'\n')
    for s,amp,f,alpha in itertools.product(m['supports'],m['imperfections_m'],m['history_preloads'],[0,8]):
        if alpha and (amp!=.002 or f!=.5):continue
        errors=[next(v['analytical_normalized_error'] for v in histories if (v['support'],v['imperfection_m'],v['preload_factor'],v['alpha'],v['angle'],v['dt_s'])==(s,amp,f,alpha,0,dt)) for dt in m['timesteps_s']];check(errors[1]<=t['timestep_refinement_ratio_max']*errors[0]+t['timestep_refinement_floor'],'crooked timestep refinement')
    rollbacks=[]
    for s in m['supports']:
        r=run('stationary',s,8,.002,.75*ref.beam.euler(s),ticks=100)
        if r:
            for v in r['frames']:
                check(v['applied']==r['held_load'],'stationary held load')
                for x,y in zip(v['displacement'],r['equilibrium']['displacement']):near(x,y,t['equilibrium_absolute_m_rad'],0,'stationary crooked equilibrium')
        u,U,K,mass,w,phi=reference(s,8,.002,.5);free=ref.beam.free_indices(8,s);released=[sum(x*y*m['seed_peak_lateral_m'] for x,y in zip(row,phi)) if i in free else 0 for i,row in enumerate(K)];r=run('rollback',s,8,.002,.5*ref.beam.euler(s),ticks=10,released=released)
        if r:check(r['cancellations']==4 and r['state_points_output_atomic'] and r['retry_exact'] and r['held_load_preserved'],'crooked atomic cancellation/retry');rollbacks.append(r)
    report=dict(status='failed' if failures else 'passed',checks=checks,failures=failures,contract_sha256=hashlib.sha256(raw).hexdigest(),operators=operators,histories=histories,rollbacks=rollbacks)
    (a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(status=report['status'],checks=checks,failures=failures)));return bool(failures)


if __name__=='__main__':raise SystemExit(main())
