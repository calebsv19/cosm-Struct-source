"""Frozen harmonic portal acceptance, with independent modal/work references."""
import argparse,hashlib,itertools,json,math,subprocess
from pathlib import Path
import portal_convergence_reference as ref
import portal_forcing_reference as forcing


def main():
    p=argparse.ArgumentParser();p.add_argument('--probe',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    raw=Path(__file__).with_name('portal_forcing_contract.json').read_bytes();c=json.loads(raw);m=c['matrix'];t=c['tolerances'];checks=0;failures=[];histories=[];counts=[3,2,3]
    def check(ok,label):
        nonlocal checks
        checks+=1
        if not ok and len(failures)<80:failures.append(label)
    def near(x,y,absolute,relative,label):check(abs(x-y)<=absolute+relative*abs(y),f'{label}: {x:.12g} vs {y:.12g}')
    u=ref.equilibrium(counts,c['held_n_per_corner']);U,g,K=ref.evaluate(counts,u);M=ref.mass(counts);w,phi,residual=ref.first_mode(K,M,ref.free_indices(counts));check(residual<1e-7,'independent generalized mode')
    static=m['static_modal_amplitude_m'];amplitude=[v*static if i in ref.free_indices(counts) else 0 for i,v in enumerate(ref.multiply(K,phi))];norm=ref.quadratic(M,phi)
    def run(mode,ratio,alpha,dt,cutoff,ticks):
        cmd=[str(a.probe),mode,str(dt),str(alpha),str(ticks),str(ratio*w),str(cutoff),'columns'];r=subprocess.run(cmd,input=' '.join(map(str,amplitude)),capture_output=True,text=True,timeout=180);check(r.returncode==0,'probe '+str(cmd[1:])+': '+r.stderr);return json.loads(r.stdout) if not r.returncode else None
    configs=[(ratio,alpha,dt,2.) for ratio,alpha,dt in itertools.product(m['frequency_ratios'],m['alpha_per_s'],m['dt_s'])]+[(ratio,alpha,dt,m['cutoff_time_s']) for ratio,alpha,dt in itertools.product(m['cutoff_ratios'],m['alpha_per_s'],m['dt_s'])]
    for ratio,alpha,dt,cutoff in configs:
        omega=ratio*w;ticks=round(m['duration_s']/dt);r=run('history',ratio,alpha,dt,cutoff,ticks)
        if r is None:continue
        base=r['equilibrium'];held=r['held_load'];scalar=forcing.newmark(w,alpha,omega,dt,ticks,static,cutoff);energy_scale=max(.5*norm*(v*v+w*w*q*q) for q,v in scalar);forcing_work=0.;previous=None;shape=analytic=energy=balance_max=0.;coords=[];mechanical=[]
        for i,(frame,expected) in enumerate(zip(r['frames'],scalar)):
            time=i*dt;factor=math.sin(omega*time) if time<=cutoff else 0.;want=[x+factor*y for x,y in zip(held,amplitude)]
            for x,y in zip(frame['applied'],want):near(x,y,1e-12,1e-12,'held plus endpoint harmonic load')
            check(frame['tick']==i and frame['time_s']==time,'fixed physical clock');check(frame['plastic']==0 and frame['lambda']>1e-10,'stable elastic forced response')
            du=[x-y for x,y in zip(frame['displacement'],base['displacement'])];q=sum(x*y for x,y in zip(ref.multiply(M,phi),du))/norm;coords.append(q)
            for x,v in zip(du,phi):
                error=abs(x-v*expected[0]);shape=max(shape,error/static);check(error<=t['history_absolute']+t['history_over_static_amplitude']*static,'full forced modal Newmark history')
            analytic=max(analytic,abs(q-forcing.analytic(w,alpha,omega,time,static,cutoff)[0])/static)
            E=frame['elastic_j']-base['elastic_j']-sum(F*x for F,x in zip(held,du))+frame['kinetic_j'];mechanical.append(E)
            near(frame['kinetic_j'],ref.quadratic(M,frame['velocity'])/2,1e-12,1e-8,'independent kinetic energy')
            if previous:
                forcing_work+=sum(.5*(old+new-2*F)*(x-y) for old,new,F,x,y in zip(previous['applied'],frame['applied'],held,frame['displacement'],previous['displacement']))
                held_work=sum(F*(x-y) for F,x,y in zip(held,frame['displacement'],r['frames'][0]['displacement']))
                near(frame['external_work_j'],held_work+forcing_work,t['work_absolute_j'],t['work_relative'],'endpoint trapezoidal work')
            defect=E+frame['damping_work_j']-forcing_work;energy=max(energy,abs(defect)/energy_scale);check(abs(defect)<=t['energy_absolute_j']+t['energy_relative']*energy_scale,'incremental forced energy ledger');near(frame['energy_balance_j'],defect,1e-12,1e-7,'public energy ledger')
            balance=[0.,0.,0.]
            for node,(x0,y0) in enumerate(ref.geometry(counts)):
                b=[frame['applied'][3*node+j]+frame['reaction'][3*node+j]-frame['inertial'][3*node+j]-frame['damping'][3*node+j] for j in range(3)];balance[0]+=b[0];balance[1]+=b[1];balance[2]+=(x0+frame['displacement'][3*node])*b[1]-(y0+frame['displacement'][3*node+1])*b[0]+b[2]
            balance_max=max(balance_max,max(map(abs,balance)));check(max(map(abs,balance))<=t['force_moment_absolute'],'global force/moment including inertia/damping');previous=frame
        if dt==min(m['dt_s']):check(analytic<=t['analytic_finest_over_static_amplitude'],'finest continuous forced history')
        transfer=None
        if alpha and cutoff>m['duration_s']:
            delta=w*w-omega*omega;denominator=delta*delta+(alpha*omega)**2;A=w*w*static*delta/denominator;B=-w*w*static*alpha*omega/denominator
            ss=cc=sc=ys=yc=0.
            for i,q in enumerate(coords):
                time=i*dt;homogeneous=forcing.free(w,alpha,time,-B,-A*omega)[0];y=q-homogeneous;sine=math.sin(omega*time);cosine=math.cos(omega*time);ss+=sine*sine;cc+=cosine*cosine;sc+=sine*cosine;ys+=y*sine;yc+=y*cosine
            aa=(ys*cc-yc*sc)/(ss*cc-sc*sc);bb=(yc*ss-ys*sc)/(ss*cc-sc*sc);measured=math.hypot(aa,bb)/static;want=math.hypot(A,B)/static;near(measured,want,0,t['steady_transfer_relative'],'transient-corrected particular transfer');transfer=dict(expected_amplification=want,measured_amplification=measured,expected_phase_rad=math.atan2(B,A),measured_phase_rad=math.atan2(bb,aa))
        if cutoff<m['duration_s'] and alpha:
            start=round(cutoff/dt)+1;check(all(y<=x+1e-12+1e-7*energy_scale for x,y in zip(mechanical[start:],mechanical[start+1:])),'passive ring-down after force removal')
        key=f'r{ratio}-a{alpha}-dt{dt}-cut{cutoff}';histories.append(dict(key=key,ratio=ratio,alpha=alpha,dt_s=dt,cutoff_s=cutoff,shape_over_static=shape,analytic_over_static=analytic,energy_relative_defect=energy,maximum_balance_error=balance_max,peak_sway_m=max(map(abs,coords)),transfer=transfer))
        r['frames']=[frame for frame in r['frames'] if frame['tick']%(ticks//100)==0];(a.output/(key+'.json')).write_text(json.dumps(r,separators=(',',':'))+'\n')
    for ratio,alpha,cutoff in sorted(set((r['ratio'],r['alpha'],r['cutoff_s']) for r in histories)):
        errors=[next(r['analytic_over_static'] for r in histories if (r['ratio'],r['alpha'],r['cutoff_s'],r['dt_s'])==(ratio,alpha,cutoff,dt)) for dt in m['dt_s']];check(errors[1]<=t['timestep_ratio']*errors[0]+t['timestep_floor'],'forced timestep refinement')
    controls=run('controls',1,0,.0005,2,10)
    if controls:check(controls['status']=='passed' and controls['sampled_cancellations']==4 and controls['retry_exact'],'forced atomic controls')
    report=dict(status='failed' if failures else 'passed',checks=checks,failures=failures,contract_sha256=hashlib.sha256(raw).hexdigest(),frequency_hz=w/(2*math.pi),static_amplitude_m=static,histories=histories,controls=controls)
    (a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:report[k] for k in ['status','checks','failures']}));return bool(failures)


if __name__=='__main__':raise SystemExit(main())
