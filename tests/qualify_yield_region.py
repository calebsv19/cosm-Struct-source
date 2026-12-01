"""Frozen factor-isolated local-accuracy acceptance, with independent references."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import subprocess
import nonuniform_bending_reference as physical
import yield_region_reference as ref


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--probe',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    raw=Path(__file__).with_name('yield_region_contract.json').read_bytes();contract=json.loads(raw)
    original=Path(__file__).with_name('nonuniform_bending_contract.json').read_bytes()
    assert hashlib.sha256(original).hexdigest()==contract['base_contract_sha256']
    checks=0;failures=[];summaries=[];runs={}
    def check(ok,label):
        nonlocal checks
        checks+=1
        if not ok:failures.append(label)
    def near(x,y,absolute,label,rtol=1e-6):check(abs(x-y)<=absolute+rtol*abs(y),f'{label}: {x:.12g} vs {y:.12g}')
    def gate(x,key,label):check(x<=contract['tolerances'][key],f'{label} {key}: {x:.9g}')
    continuous={case:physical.continuous(case,8192) for case in contract['cases']}
    refs={}
    for case,mesh,rule,inc in itertools.product(contract['cases'],contract['mesh'],contract['rules'],contract['increments']):
        label=f'{case}-{mesh}-{rule}-i{inc}';grid=contract['mesh'][mesh]
        run=subprocess.run([str(a.probe),case,mesh,rule,str(inc)],capture_output=True,text=True,timeout=30)
        check(run.returncode==0,label+' refusal '+run.stderr)
        if run.returncode:continue
        r=json.loads(run.stdout);runs[case,mesh,rule,inc]=r
        (a.output/(label+'.json')).write_text(run.stdout)
        expected=refs.setdefault((case,mesh,rule),ref.discrete(grid,rule,case))
        near(r['physical_mass_kg'],3.925,1e-12,label+' mass',0)
        xs,ws=ref.lobatto() if rule=='composite_lobatto16' else ([2*(i+.5)/16-1 for i in range(16)],[.125]*16)
        for f in range(16):
            near(r['fiber_y_m'][f],physical.D*xs[f]/2,1e-16,label+' fiber position',0)
            near(r['fiber_area_m2'][f],physical.B*physical.D*ws[f]/2,1e-16,label+' fiber area',0)
            check(r['fiber_area_m2'][f]>0,label+' positive area')
        if rule=='composite_lobatto16':
            check(r['fiber_y_m'][0]==-.01 and r['fiber_y_m'][-1]==.01,label+' both surfaces')
            for power in range(6):
                moment=sum(2*area/(physical.B*physical.D)*(y/.01)**power for area,y in zip(r['fiber_area_m2'],r['fiber_y_m']))
                near(moment,0 if power%2 else 2/(power+1),4e-15,label+f' exact moment {power}',0)
        front_errors=[]
        for phase,(state,want) in enumerate(zip(r['frames'],expected)):
            tag=label+f'/{phase}';force=physical.PEAKS[case]*physical.FACTORS[phase]
            for j,value in enumerate([0.,-force,-force*.5]):near(state['support'][j],value,1e-5 if j==2 else 1e-4,tag+' reaction')
            check(max(map(abs,state['balance']))<=1e-4,tag+' equilibrium')
            for key in ['elastic_j','hardening_j','dissipation_j','internal_work_j']:near(state[key],want[key],1e-6,tag+'/'+key)
            for i,node in enumerate(want['nodes']):
                for j,value in enumerate(node):near(state['displacement'][3*i+j],value,1e-9,tag+' node')
            for sample,reference in zip(state['samples'],want['samples']):
                for j,value in enumerate(reference):near(sample[j],value,1e-8 if j==3 else 1e-9,tag+' sample')
            for g,(s,w) in enumerate(zip(state['sections'],want['sections'])):
                near(s['x_m'],w['x_m'],1e-14,tag+' station',0)
                near(s['moment_nm'],w['moment_nm'],1e-5,tag+' moment')
                near(s['axial_n'],0,1e-4,tag+' axial')
                near(s['curvature_per_m'],w['curvature_per_m'],1e-8,tag+' curvature')
                for f,point in enumerate(w['points']):
                    for j,value in enumerate(point):near(state['points'][16*g+f][j],value,10 if j==3 else 1e-10,tag+' material')
            for e in range(8):
                h=grid[e+1]-grid[e];k0,k1=[want['sections'][2*e+j]['curvature_per_m'] for j in range(2)]
                for j in range(2):
                    target=(k0+k1)/2+(j-.5)*math.sqrt(3)*(k1-k0)
                    near(state['one_sided_curvature'][2*e+j][1],target,1e-8,tag+' one-sided curvature')
                ends=[0,-force,-force*(.5-grid[e]),0,force,force*(.5-grid[e+1])]
                for j,value in enumerate(ends):near(state['end_forces'][e][j],value,1e-5 if j%3==2 else 1e-4,tag+' member ends')
            yielded=[s for s in state['sections'] if s['q_max']>1e-12]
            last=max((s['x_m'] for s in yielded),default=0.)
            first=min((s['x_m'] for s in state['sections'] if s['q_max']<=1e-12 and s['x_m']>=last),default=.5)
            estimate=(last+first)/2 if yielded else 0.
            front=physical.yield_front(physical.PEAKS[case]*max(physical.FACTORS[:phase+1]))
            front_errors.append(abs(estimate-front)/.5)
        # The first yielded station is bracketed from a fresh native history.
        onset=r['sampled_onset'];actual=(onset['low_force_n']+onset['high_force_n'])/2
        check(onset['low_q']<=1e-12<onset['high_q'],label+' observed yield transition')
        EI=physical.E*physical.I;kp=physical.section.invert_continuous(1100.)
        root_q=max(physical.E*kp*.01-physical.Y,0)/(physical.E+physical.H)
        root_residual=kp-1100/EI
        row=dict(case=case,mesh=mesh,rule=rule,increments=inc,onset_error=abs(actual/(physical.onset_moment()/.5)-1),front_error_over_span=max(front_errors),peak_tip_m=r['frames'][3]['samples'][-1][1],residual_tip_m=r['frames'][5]['samples'][-1][1],dissipation_j=r['frames'][5]['dissipation_j'])
        if case=='plastic':
            row['root_surface_q_error']=abs(max(s['q_max'] for s in r['frames'][3]['sections'])/root_q-1)
            row['root_residual_curvature_error']=abs(r['frames'][5]['one_sided_curvature'][0][1]/root_residual-1)
            errors=[]
            for x,k in r['frames'][5]['one_sided_curvature']:
                exact=physical.section.invert_continuous(2200*(.5-x))-2200*(.5-x)/EI
                errors.append(abs(k-exact)/root_residual)
            row['one_sided_residual_curvature_error']=max(errors)
        if mesh=='graded' and rule=='composite_lobatto16':
            gate(row['onset_error'],'onset_relative',label)
            gate(max(front_errors),'front_over_span',label)
            for phase,key in [(3,'peak_shape_relative'),(5,'residual_shape_relative')]:
                if case=='elastic' and phase==5:continue
                errors=[abs(s[j]/w[j]-1) for s,w in zip(r['frames'][phase]['samples'][1:],continuous[case][phase]['samples'][1:]) for j in [1,2]]
                row[key]=max(errors);gate(max(errors),key,label)
                for name in ['elastic_j','hardening_j','dissipation_j','internal_work_j']:
                    value=continuous[case][phase][name]
                    if value>1e-12:gate(abs(r['frames'][phase][name]/value-1),'energy_relative',label+f'/{phase}/{name}')
            if case=='plastic':
                gate(row['root_surface_q_error'],'root_surface_q_relative',label)
                gate(row['root_residual_curvature_error'],'root_residual_curvature_relative',label)
                gate(row['one_sided_residual_curvature_error'],'one_sided_residual_curvature_normalized',label)
        for x,y in zip(r['frames'][3]['points'],r['frames'][5]['points']):
            for j in [1,2]:near(x[j],y[j],1e-10,label+' elastic unload retains plastic history',0)
        summaries.append(row)
    for (case,mesh,rule,inc),r in runs.items():
        base=runs[case,mesh,rule,8]
        for x,y in zip(r['frames'],base['frames']):
            for sx,sy in zip(x['samples'],y['samples']):
                for j in range(4):near(sx[j],sy[j],1e-8,'increment invariance',0)
            for key in ['elastic_j','hardening_j','dissipation_j']:near(x[key],y[key],1e-6,'increment energy',0)
    report=dict(status='failed' if failures else 'passed',checks=checks,cases=len(runs),contract_sha256=hashlib.sha256(raw).hexdigest(),failures=failures,summaries=summaries,limits=contract['limits'])
    (a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(status=report['status'],checks=checks,cases=len(runs),failures=failures[:20])))
    return bool(failures)

if __name__=='__main__':raise SystemExit(main())
