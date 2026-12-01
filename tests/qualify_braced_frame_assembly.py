"""Scenario-driven independent checks; NumPy is validation-only.

Frozen gates: independent static/operator/modal agreement 1e-6 relative;
story-cut imbalance <1e-6 N; 4->6 segment first-six frequencies <1%;
finest pulse displacement <0.5% of its own response scale, improving with dt.
"""
import argparse
import json
import math
import sys
from pathlib import Path
import numpy as np
from braced_frame_reference import assemble, exact_pulse

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from braced_frame_assembly import model, static_summary, encoded, pulse_history
from ss4.native import NativeSession, identity
from ss4.contracts import Refusal


def qualify(binary, output):
    output.mkdir(parents=True, exist_ok=False)
    checks = 0
    def check(value, message):
        nonlocal checks
        checks += 1
        if not value:
            raise AssertionError(message)
    def close(actual, expected, label, relative=1e-6, floor=1e-10):
        a, b = np.asarray(actual), np.asarray(expected)
        check(np.linalg.norm(a-b) <= floor+relative*np.linalg.norm(b), label)
    statics, frequencies, reference_stats, references = {}, {}, {}, {}
    with NativeSession(binary, output) as session:
        for braced in (True, False):
            label = 'braced' if braced else 'unbraced'
            frequencies[label] = []
            for subdivisions in (1,2,4,6):
                for loading in ('vertical','lateral','combined','reverse'):
                    scene = model(subdivisions,braced,loading)
                    path = output/'model.json'; path.write_bytes(encoded(scene))
                    result = session.solve(path); ref = assemble(scene)
                    node_results={n['id']:n for n in result['nodes']}
                    u = np.array([[node_results[n['id']][k] for k in ('ux_m','uy_m','rz_rad')] for n in scene['nodes']]).ravel()
                    close(u,ref['u'],'Independent static displacement')
                    by_id = {m['id']:m for m in result['members']}
                    for mid, end in ref['end_forces'].items():
                        close(by_id[mid]['end_forces'],end,'Independent signed member end forces',floor=1e-7)
                    support_results={s['id']:s for s in result['supports']}
                    for support in scene['supports']:
                        actual=support_results[support['id']]
                        node = next(i for i,n in enumerate(scene['nodes']) if n['id']==support['node'])
                        close([actual[k] for k in ('fx_n','fy_n','mz_nm')],ref['reactions'][3*node:3*node+3],
                              'Independent support reaction',floor=1e-7)
                    report=static_summary(scene,result)
                    for cut in report['cuts']:
                        check(abs(cut['imbalance_n'])<1e-6,'Actual story-cut equilibrium')
                        check(abs(cut['vertical_imbalance_n'])<1e-6,'Vertical story-cut equilibrium')
                        check(abs(cut['moment_imbalance_nm'])<1e-6,'Story-cut moment equilibrium')
                    check(result['diagnostics']['force_balance_n']<1e-6,'Global force balance')
                    check(result['diagnostics']['moment_balance_nm']<1e-6,'Global moment balance')
                    check(not result['diagnostics']['limits_exceeded'],'Illustrative elastic limits')
                    close(result['diagnostics']['strain_energy_j'],float(.5*ref['u']@ref['force']),'Independent energy')
                    statics[label,subdivisions,loading] = u
                    if loading=='lateral':
                        base=session.call('dynamic_baseline',dict(path='model.json',mode_count=12))
                        n=base['free_coordinates']
                        # Match declared native ordering, rather than assuming node sort order.
                        order={node['id']:i for i,node in enumerate(scene['nodes'])}
                        ix=np.array([3*order[e['id']]+e['component'] for e in base['free_order']])
                        close(np.array(base['stiffness']).reshape(n,n),ref['k'][np.ix_(ix,ix)],'Independent K',floor=1e-6)
                        close(np.array(base['mass']).reshape(n,n),ref['mass'][np.ix_(ix,ix)],'Independent consistent M')
                        close([m['frequency_hz'] for m in base['modes']],ref['frequencies'][:12],'Independent modes')
                        frequencies[label].append([m['frequency_hz'] for m in base['modes']])
                        references[label,subdivisions]=(ref,base,scene)
                        if subdivisions==4:
                            gamma=ref['phi'].T@ref['force'][ref['free']]
                            shares=gamma*gamma/ref['eigen'];shares/=sum(shares)
                            reference_stats[label]=dict(static=report,
                                modal_load_energy_shares=shares[:12].tolist(),
                                dominant_load_mode=int(np.argmax(shares))+1,
                                dominant_load_frequency_hz=float(ref['frequencies'][np.argmax(shares)]))
                close(statics[label,subdivisions,'combined'],statics[label,subdivisions,'vertical']+statics[label,subdivisions,'lateral'],'Load superposition')
                close(statics[label,subdivisions,'reverse'],-statics[label,subdivisions,'lateral'],'Signed reversal')
            change=np.abs(np.array(frequencies[label][2][:6])/np.array(frequencies[label][3][:6])-1)
            check(max(change)<.01,'First six frequency mesh sensitivity <1%')
            reference_stats[label]['first_six_mesh_relative_change']=change.tolist()
            close(statics[label,1,'lateral'][:27],statics[label,4,'lateral'][:27],'Original-node static mesh invariance')
        check(abs(reference_stats['braced']['static']['roof_mean_ux_m'])<abs(reference_stats['unbraced']['static']['roof_mean_ux_m']), 'Bracing reduces sway')
        # Full continuous modal reference; no native matrices or native initial state.
        transients={}
        for label in ('braced','unbraced'):
            ref,base,scene=references[label,4]
            (output/'model.json').write_bytes(encoded(scene))
            errors=[];peak_scales=[];outputs=[]
            for dt in (.001,.0005,.00025):
                result=session.call('transient_probe',dict(path='model.json',dt_s=dt,steps=round(.5/dt),
                    sample_every=round(.0025/dt) if dt!=.001 else 5,
                    history=pulse_history(),initial=dict(kind='zero'),damping=dict(alpha_m=1.,beta_k=0.)))
                times=np.array([r['time_s'] for r in result['samples']])
                expected=exact_pulse(ref,times)
                order={node['id']:i for i,node in enumerate(scene['nodes'])}
                ix=np.array([np.where(ref['free']==3*order[e['id']]+e['component'])[0][0] for e in base['free_order']])
                actual=np.array([row['u'] for row in result['samples']])
                # Compare translations separately from rotations, with explicit units.
                columns=[i for i,e in enumerate(base['free_order']) if e['component']<2]
                scale=float(np.max(np.abs(expected[:,ix[columns]])))
                error=float(np.max(np.abs(actual[:,columns]-expected[:,ix[columns]])))
                errors.append(error/scale);peak_scales.append(scale);outputs.append(result)
                check(result['maximum_step_relative_residual']<=1e-10,'Every-step residual')
                check(result['maximum_energy_balance_error_j']<1e-8,'Discrete energy ledger')
                check(result['samples'][-1]['dissipated_work_j']>0,'Passive damping')
                # Whole-body forces balance only after inertia/damping are included.
                full=result['final_full'];nodes={n['id']:n for n in scene['nodes']}
                for axis in (0,1,2):
                    direction=np.array([float(e['component']==axis) if axis<2 else
                        1. if e['component']==2 else -nodes[e['id']]['y_m'] if e['component']==0 else nodes[e['id']]['x_m']
                        for e in result['full_order']])
                    residual=direction@(np.array(full['constraint'])+full['applied']-np.array(full['inertial'])-full['damping'])
                    check(abs(residual)<1e-6,'Dynamic force/moment balance including inertia')
            check(errors[-1]<.005,'Finest continuous-reference response <0.5%')
            check(errors[-1]<errors[0]/5,'Timestep refinement improves response')
            transients[label]=dict(translation_relative_errors=errors,reference_peak_translation_m=peak_scales[-1])
            (output/f'{label}-probe.json').write_bytes(encoded(outputs[-1]))
        # A bad mechanism must refuse and leave static owner intact.
        state=session.call('session_state',{})
        bad=model();bad['supports']=[];(output/'mechanism.json').write_bytes(encoded(bad))
        try:
            session.call('dynamic_baseline',dict(path='mechanism.json'))
        except Refusal:
            check(True,'Unsupported mechanism refused')
        else:
            raise AssertionError('Unsupported free-flight mechanism accepted')
        check(session.call('session_state',{})==state,'Refusal preserves accepted static owner')
    report=dict(schema='structural_sim_braced_frame_qualification_v1',passed=True,checks=checks,
                native=identity(binary),frequencies_hz=frequencies,reference=reference_stats,transient=transients,
                scope='Selected rigid-jointed elastic two-storey assembly; not buckling/capacity validation')
    (output/'result.json').write_bytes(encoded(report))
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();qualify(a.binary,a.output)
