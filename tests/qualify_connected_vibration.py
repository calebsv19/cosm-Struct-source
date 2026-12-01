"""Frozen portal qualification; references never consume native equilibrium."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import subprocess
import connected_vibration_reference as ref


def main():
    p=argparse.ArgumentParser();p.add_argument('--probe',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    raw=Path(__file__).with_name('connected_vibration_contract.json').read_bytes();c=json.loads(raw);m,t=c['matrix'],c['tolerances'];checks=0;failures=[];operators=[];histories=[];cache={};controls={}
    def check(ok,label):
        nonlocal checks
        checks+=1
        if not ok and len(failures)<80:failures.append(label)
    def near(x,y,absolute,relative,label):check(abs(x-y)<=absolute+relative*abs(y),f'{label}: {x:.12g} vs {y:.12g}')
    def run(mode,s,P,dt=.0005,alpha=0,ticks=1,mirror=False,angle=0,released=None):
        command=[str(a.probe),mode,'mirror' if mirror else 'portal',str(3*s),str(P),str(dt),str(alpha),str(ticks),str(angle),'0']
        result=subprocess.run(command,input=' '.join(str(x) for x in released) if released is not None else '',capture_output=True,text=True,timeout=120)
        check(result.returncode==0,'probe '+str(command[1:])+': '+result.stderr)
        return json.loads(result.stdout) if not result.returncode else None
    def reference(s,P):
        if (s,P) not in cache:
            u=ref.equilibrium(s,P);U,g,K=ref.evaluate(s,u);mass=ref.mass(s);free=ref.free_indices(s);w,phi=ref.first_mode(K,mass,free);cache[s,P]=u,U,K,mass,w,phi
        return cache[s,P]
    def transform(vector,mirror=False,angle=0):
        v=[(-x if mirror and i%3!=1 else x) for i,x in enumerate(vector)]
        return ref.rotate(v,angle)
    configs=[(s,P,False,0) for s,P in itertools.product(m['subdivisions'],m['preloads_n'])]+[(2,200,True,0),(2,200,False,m['rotation_control_rad'])]
    for s,P,mirror,angle in configs:
        r=run('operators',s,P,mirror=mirror,angle=angle)
        if r is None:continue
        u,U,K,mass,w,phi=reference(s,P);native=r['equilibrium'];free=ref.free_indices(s);base=ref.rotate(native['displacement'],-angle);base=transform(base,mirror)
        for x,y in zip(base,u):near(x,y,t['equilibrium_absolute_m_rad'],t['equilibrium_relative'],'independent portal equilibrium')
        check(native['plastic']==0 and native['lambda']>1e-10,'stable elastic equilibrium')
        for x,y in zip(native['applied'],ref.held(s,P,angle)):near(x,y,1e-12,0,'held load vector')
        _,g,Klocal=ref.evaluate(s,base);_,_,Knative=ref.evaluate(s,native['displacement'],mirror,angle)
        matrix_error=0
        for i,row in enumerate(Knative):
            for j,want in enumerate(row):
                near(r['stiffness'][i][j],want,t['stiffness_absolute'],t['matrix_relative'],'independent AD loaded tangent')
                near(r['mass'][i][j],mass[i] if i==j else 0,t['mass_absolute'],t['matrix_relative'],'reference-volume diagonal mass')
                matrix_error=max(matrix_error,abs(r['stiffness'][i][j]-want)/(t['stiffness_absolute']+t['matrix_relative']*abs(want)))
        wn,_=ref.first_mode(Klocal,mass,free);near(wn,w,0,t['native_reference_frequency_relative'],'native/reference equilibrium frequency')
        load=ref.held(s,P);check(max(abs(g[i]-load[i]) for i in free)<=t['force_moment_balance_n_nm'],'native independent residual')
        force=[sum(x*y for x,y in zip(K[i],phi)) for i in free];eigenerror=max(abs(v-w*w*mass[i]*phi[i]) for i,v in zip(free,force))/max(abs(v) for v in force);check(eigenerror<=t['eigen_residual_relative'],'independent generalized eigenpair residual')
        _,gr,_=ref.evaluate(s,u);check(max(abs(gr[i]-load[i]) for i in free)<=t['reference_residual_n_nm'],'reference equilibrium residual')
        check(ref.beam.positive(ref.beam.reduced(K,free)),'positive loaded tangent')
        # Symmetric portal: corner translation/rotation parity and nonzero shared rotation.
        if not mirror and not angle and P:
            left,right=s,2*s;near(u[3*left],-u[3*right],2e-9,0,'portal symmetric x');near(u[3*left+1],u[3*right+1],2e-9,0,'portal symmetric y');near(u[3*left+2],-u[3*right+2],2e-9,0,'portal rotation parity')
            check(abs(phi[3*left+2])>1e-6,'sway mode exercises shared corner rotation')
        if s==1 and P==200 and not mirror and not angle:
            for j in free:
                plus=u.copy();minus=u.copy();h=1e-7;plus[j]+=h;minus[j]-=h;Up,gp,_=ref.evaluate(s,plus);Um,gm,_=ref.evaluate(s,minus)
                near((Up-Um)/(2*h),gr[j],t['reference_fd_gradient_absolute'],0,'AD energy gradient finite difference')
                for i in range(len(u)):near((gp[i]-gm[i])/(2*h),K[i][j],t['stiffness_absolute'],t['reference_fd_hessian_relative'],'AD Hessian finite difference')
        operators.append(dict(subdivisions=s,preload_n=P,mirror=mirror,angle=angle,frequency_hz=w/(2*math.pi),native_equilibrium_frequency_hz=wn/(2*math.pi),eigen_residual_relative=eigenerror,maximum_displacement_error=max(abs(x-y) for x,y in zip(base,u)),matrix_tolerance_fraction=matrix_error,held_displacement=u,mode=phi))
    for s in m['subdivisions']:
        freq=[v['frequency_hz'] for v in operators if v['subdivisions']==s and not v['mirror'] and not v['angle']]
        check(len(freq)==4 and all(y<x for x,y in zip(freq,freq[1:])),'portal frequency softens with compression')
    configs=[(2,P,dt,0,False,0) for P,dt in itertools.product(m['history_preloads_n'],m['timesteps_s'])]
    # Histories on both meshes expose mass/discretization sensitivity.
    configs += [(1,P,dt,0,False,0) for P,dt in itertools.product(m['history_preloads_n'],m['timesteps_s'])]
    configs += [(2,150,dt,8,False,0) for dt in m['timesteps_s']]+[(2,150,.00025,0,True,0),(2,150,.00025,0,False,m['rotation_control_rad'])]
    for s,P,dt,alpha,mirror,angle in configs:
        u,U,K,mass,w,phi=reference(s,P);free=ref.free_indices(s);scale=m['seed_peak_lateral_m'];released=[sum(x*y*scale for x,y in zip(row,phi)) if i in free else 0 for i,row in enumerate(K)];released=transform(released,mirror,angle);ticks=round(m['duration_s']/dt)
        r=run('history',s,P,dt,alpha,ticks,mirror,angle,released)
        if r is None:continue
        base=r['equilibrium'];held=r['held_load'];norm=sum(v*x*x for v,x in zip(mass,phi));coords=[];vectors=[];mechanical=[];xy=ref.geometry(s,mirror,angle);balance_max=0
        for frame in r['frames']:
            check(frame['applied']==held,'held-only load throughout history');check(frame['plastic']==0 and frame['lambda']>1e-10,'stable elastic portal motion');check(frame['time_s']==frame['tick']*dt,'physical tick time')
            du=[x-y for x,y in zip(frame['displacement'],base['displacement'])];potential=frame['elastic_j']-base['elastic_j']-sum(F*x for F,x in zip(held,du));mechanical.append(potential+frame['kinetic_j']);du=transform(ref.rotate(du,-angle),mirror);vectors.append(du);coords.append(sum(v*x*y for v,x,y in zip(mass,phi,du))/norm)
            near(frame['kinetic_j'],sum(v*x*x/2 for v,x in zip(mass,frame['velocity'])),t['mass_absolute'],t['matrix_relative'],'independent kinetic energy')
            if frame['tick']:near(frame['external_work_j'],sum(F*(x-y) for F,x,y in zip(held,frame['displacement'],r['frames'][0]['displacement'])),t['constant_load_work_absolute_j'],t['constant_load_work_relative'],'held dead-load work')
            balance=[0.,0.,0.]
            for i,(x0,y0) in enumerate(xy):
                residual=[frame['applied'][3*i+j]+frame['reaction'][3*i+j]-frame['inertial'][3*i+j]-frame['damping'][3*i+j] for j in range(3)];x=x0+frame['displacement'][3*i];y=y0+frame['displacement'][3*i+1];balance[0]+=residual[0];balance[1]+=residual[1];balance[2]+=x*residual[1]-y*residual[0]+residual[2]
            balance_max=max(balance_max,max(abs(v) for v in balance));check(max(abs(v) for v in balance)<=t['force_moment_balance_n_nm'],'global force/moment including inertia/damping')
        initial=mechanical[0];q0=coords[0];check(initial>0,'positive incremental energy');near(initial,.5*w*w*norm*q0*q0,t['energy_absolute_j'],t['initial_modal_energy_relative'],'initial modal energy');scalar=ref.vibration.newmark(w,alpha,dt,ticks,q0);shape=energy=0
        for frame,du,expected,E in zip(r['frames'],vectors,scalar,mechanical):
            for x,v in zip(du,phi):
                difference=abs(x-v*expected[0]);shape=max(shape,difference/abs(q0));check(difference<=t['history_absolute_m_rad']+t['history_normalized_absolute']*abs(q0),'full portal discrete Newmark history')
            defect=E+frame['damping_work_j']-initial;energy=max(energy,abs(defect)/initial);check(abs(defect)<=t['energy_absolute_j']+t['energy_over_initial_vibration']*initial,'incremental energy ledger');near(frame['energy_balance_j'],defect,t['energy_absolute_j'],1e-7,'public incremental ledger')
        analytic=max(abs(q-ref.vibration.analytic(w,alpha,i*dt,q0))/abs(q0) for i,q in enumerate(coords))
        if dt==min(m['timesteps_s']):check(analytic<=t['finest_analytical_history_normalized'],'finest analytical history')
        if alpha:
            check(all(y<=x+t['energy_absolute_j']+t['damped_energy_increase_over_initial']*initial for x,y in zip(mechanical,mechanical[1:])),'passive decay');check(mechanical[-1]/initial<=t['damped_final_fraction_max'],'damped final energy')
        cross=[dt*(i+x/(x-y)) for i,(x,y) in enumerate(zip(coords,coords[1:])) if x>0>=y];measured=2*math.pi/(cross[1]-cross[0]) if len(cross)>1 else None;check(measured is not None,'two downward crossings')
        if measured:near(measured,math.sqrt(w*w-alpha*alpha/4),0,t['measured_frequency_relative'],'measured portal frequency')
        key=f's{s}-p{P}-dt{dt}-d{alpha}-m{int(mirror)}-r{angle}';histories.append(dict(key=key,subdivisions=s,preload_n=P,dt_s=dt,alpha=alpha,mirror=mirror,angle=angle,frequency_hz=w/(2*math.pi),measured_frequency_hz=measured/(2*math.pi) if measured else None,analytical_normalized_error=analytic,shape_normalized_error=shape,energy_relative_defect=energy,initial_vibration_j=initial,stored_to_vibration_energy_ratio=base['elastic_j']/initial,final_energy_fraction=mechanical[-1]/initial,maximum_balance_error=balance_max))
        r['frames']=[v for v in r['frames'] if v['tick']%max(1,ticks//100)==0 or v['tick']==ticks];(a.output/(key+'.json')).write_text(json.dumps(r,separators=(',',':'))+'\n');controls[s,P,dt,alpha,mirror,angle]=r
    for s,P,alpha in [(s,P,0) for s,P in itertools.product(m['subdivisions'],m['history_preloads_n'])]+[(2,150,8)]:
        errors=[next(v['analytical_normalized_error'] for v in histories if (v['subdivisions'],v['preload_n'],v['alpha'],v['mirror'],v['angle'],v['dt_s'])==(s,P,alpha,False,0,dt)) for dt in m['timesteps_s']];check(errors[1]<=t['timestep_refinement_ratio_max']*errors[0]+t['timestep_refinement_floor'],'timestep refinement')
    for mirror,angle in [(True,0),(False,m['rotation_control_rad'])]:
        normal=controls[2,150,.00025,0,False,0];other=controls[2,150,.00025,0,mirror,angle]
        for va,vb in zip(normal['frames'],other['frames']):
            for x,y in zip(transform(va['displacement'],mirror,angle),vb['displacement']):near(x,y,t['rotation_absolute_m_rad'],0,'mirror/rotation complete sampled history')
    rollbacks=[]
    for s in m['subdivisions']:
        r=run('stationary',s,300,ticks=100)
        if r:
            for v in r['frames']:
                check(v['applied']==r['held_load'],'stationary held load')
                for x,y in zip(v['displacement'],r['equilibrium']['displacement']):near(x,y,t['equilibrium_absolute_m_rad'],0,'stationary portal')
        u,U,K,mass,w,phi=reference(s,150);free=ref.free_indices(s);released=[sum(x*y*m['seed_peak_lateral_m'] for x,y in zip(row,phi)) if i in free else 0 for i,row in enumerate(K)];r=run('rollback',s,150,ticks=10,released=released)
        if r:check(r['cancellations']==4 and r['state_points_output_atomic'] and r['retry_exact'] and r['held_load_preserved'],'atomic cancellation/retry');rollbacks.append(r)
    report=dict(status='failed' if failures else 'passed',checks=checks,failures=failures,contract_sha256=hashlib.sha256(raw).hexdigest(),operators=operators,histories=histories,rollbacks=rollbacks)
    (a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(status=report['status'],checks=checks,failures=failures)));return bool(failures)


if __name__=='__main__':raise SystemExit(main())
