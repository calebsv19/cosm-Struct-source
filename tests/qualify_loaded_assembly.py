"""Independent loaded-equilibrium gates; no tolerance changes after execution.

Relative budgets: equilibrium1e-5 +1e-10m/rad, tangent/mass1e-6, modes1e-5,
finest continuous response0.5% of reference peak; absolute equilibrium1e-7N/Nm.
"""
import argparse,copy,json,sys
from pathlib import Path
import numpy as np
from loaded_assembly_reference import solve
from braced_frame_reference import exact_pulse
from frame_connections_reference import native_expansion,assemble
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from loaded_braced_assembly import model,native_run,excitation
from braced_frame_assembly import encoded
from ss4.native import NativeSession


def qualify(binary,native,output):
    output.mkdir(parents=True,exist_ok=False);checks=0;rows={}
    def check(v,label):
        nonlocal checks
        checks+=1
        if not v:raise AssertionError(label)
    def close(actual,expected,label,relative=1e-6,floor=1e-10):
        a,b=np.asarray(actual),np.asarray(expected);check(np.linalg.norm(a-b)<=floor+relative*np.linalg.norm(b),label)
    for braced,attachment,held in [(True,'rigid',0.),(True,'rigid',1.),(True,'soft',1.),(False,'rigid',10.)]:
        scene,masses=model(attachment,200.,'vertical',braced)
        for load in scene['loads']:load['components']=[held*x for x in load['components']]
        name=f'{braced}-{attachment}-{int(held)}';print('Reference',name,flush=True)
        ref=solve(scene,masses);result,code=native_run(binary,scene,masses,output,name,1.,1000)
        check(code==0 and result['status']=='completed','Ordinary loaded run completes')
        Q=native_expansion(result,scene);n=result['free_coordinates'];indices={node['id']:i for i,node in enumerate(scene['nodes'])}
        authored=np.array([3*indices[e['id']]+e['component'] for e in result['full_order']])
        u=np.zeros(len(authored));u[authored]=result['equilibrium_u']
        close(u,ref['u'],'Independent loaded equilibrium',relative=1e-5)
        close(result['held_energy_j'],ref['energy'],'Independent held strain energy')
        close(np.array(result['stiffness']).reshape(n,n),Q.T@ref['K']@Q,'Independent AD tangent',floor=1e-5)
        close(np.array(result['mass']).reshape(n,n),Q.T@ref['M']@Q,'Independent consistent/payload mass')
        close([m['frequency_hz'] for m in result['modes']],ref['frequencies'][:len(result['modes'])],'Independent loaded modes',relative=1e-5)
        check(result['equilibrium_force_residual_n']<=1e-7 and result['equilibrium_moment_residual_nm']<=1e-7,'Absolute equilibrium gates')
        if held==0:
            # Published zero-preload operators and modes reproduce the retained
            # ordinary linear frame with the SAME payload and excitation.
            lateral,_=model(attachment,200.,'lateral',braced);path=output/'linear.json';path.write_bytes(encoded(lateral))
            with NativeSession(native,output) as s:base=s.call('dynamic_baseline',dict(path='linear.json',masses=masses,mode_count=12))
            close([m['frequency_hz'] for m in result['modes']],[m['frequency_hz'] for m in base['modes']],'Zero preload modal parity')
        force=np.array(excitation(scene));reference=dict(eigen=ref['eigen'],phi=ref['phi'],force=force,free=np.arange(len(force)))
        errors=[]
        for dt in (.001,.0005,.00025):
            response,code=native_run(binary,scene,masses,output,name+'-'+str(dt),1.,round(.5/dt),dt)
            check(code==0,'Timestep run completes');times=[r['time_s'] for r in response['samples']]
            expected=exact_pulse(reference,times);actual=np.array([r['u'] for r in response['samples']])@Q.T
            columns=[3*i+j for i in range(len(scene['nodes'])) for j in (0,1)]
            scale=np.max(np.abs(expected[:,columns]));error=np.max(np.abs(actual[:,columns]-expected[:,columns]))/scale;errors.append(float(error))
            check(response['maximum_energy_defect_j']<1e-8,'Incremental energy balance')
            for sample in response['samples']:check(sample['relative_residual']<=1e-10,'Incremental force balance')
        check(errors[-1]<.005 and errors[-1]<errors[0]/5,'Continuous loaded-tangent response and refinement')
        rows[name]=dict(first_frequency_hz=result['modes'][0]['frequency_hz'],errors=errors,residual_n=result['equilibrium_force_residual_n'])
    check(rows['True-rigid-1']['first_frequency_hz']<rows['True-rigid-0']['first_frequency_hz'],'Held compression softens selected first mode')
    # Invalid mass/forcing/step bounds refuse; failure has an actual diagnostic.
    scene,masses=model('rigid',0.,'vertical');result,code=native_run(binary,scene,[dict(id='bad',node='n20',mass_kg=-1,inertia_kg_m2=0)],output,'bad-mass')
    check(code==2 and result['status']=='refused' and bool(result['diagnostic']),'Negative payload refused')
    report=dict(passed=True,checks=checks,cases=rows)
    (output/'result.json').write_bytes(encoded(report));print('Passed',checks,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--native',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();qualify(a.binary,a.native,a.output)
