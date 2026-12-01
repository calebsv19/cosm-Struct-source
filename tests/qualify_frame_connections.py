"""Selected assembly connection-flexibility gates, NumPy validation-only.

Before execution: static/operator/modal reference relative1e-6, cut/closure1e-6N/Nm;
four-to-six first-six frequency change<1%; finest continuous pulse translation
error<0.5% and relative-joint-rotation error<1%, with timestep refinement.
"""
import argparse
import json
import sys
from pathlib import Path
import numpy as np
from frame_connections_reference import assemble,native_expansion
from braced_frame_reference import exact_pulse
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from braced_frame_connections import model,joint_summary,modal_summary,VARIANTS
from braced_frame_assembly import static_summary,pulse_history,encoded
from ss4.native import NativeSession,identity
from ss4.contracts import Refusal


def qualify(binary,output):
    output.mkdir(parents=True,exist_ok=False);checks=0;data={};traces={};references={};statics={}
    def check(value,label):
        nonlocal checks
        checks+=1
        if not value:raise AssertionError(label)
    def close(actual,expected,label,relative=1e-6,floor=1e-10):
        a,b=np.asarray(actual),np.asarray(expected)
        check(np.linalg.norm(a-b)<=floor+relative*np.linalg.norm(b),label)
    with NativeSession(binary,output) as session:
        for braced in (True,False):
            topology='braced' if braced else 'unbraced'
            for variant in VARIANTS:
                name=f'{topology}-{variant}'
                print('Static/operator',name,flush=True)
                for loading in ('vertical','lateral','combined','reverse'):
                    scene=model(4,braced,loading,variant);path=output/'model.json';path.write_bytes(encoded(scene))
                    result=session.solve(path);ref=assemble(scene)
                    bynode={n['id']:n for n in result['nodes']};u=np.array([[bynode[n['id']][k] for k in ('ux_m','uy_m','rz_rad')] for n in scene['nodes']]).ravel()
                    close(u,ref['u'],'Independent SVD constrained displacement')
                    bymember={m['id']:m for m in result['members']}
                    for mid,force in ref['end_forces'].items():close(bymember[mid]['end_forces'],force,'Independent member end forces',floor=1e-7)
                    bysupport={s['id']:s for s in result['supports']};node_index={n['id']:i for i,n in enumerate(scene['nodes'])}
                    for support in scene['supports']:
                        i=3*node_index[support['node']]
                        close([bysupport[support['id']][k] for k in ('fx_n','fy_n','mz_nm')],ref['reactions'][i:i+3],'Support reaction',floor=1e-7)
                    summary=static_summary(scene,result);joints=joint_summary(scene,result)
                    for cut in summary['cuts']:
                        for key in ('imbalance_n','vertical_imbalance_n','moment_imbalance_nm'):check(abs(cut[key])<1e-6,'Story-cut force/moment closure')
                    for joint in joints['joints']:
                        check(joint['translation_gap_m']<1e-12,'Exact joint translations')
                        check(abs(joint['static_moment_closure_nm'])<1e-6,'Spring and member static moment closure')
                        if joint['stiffness_nm_rad']:
                            expected=ref['springs'][joint['id']+'-rot']
                            close(joint['relative_rotation_rad'],expected['rotation'],'Independent joint rotation')
                            close(joint['moment_on_frame_nm'],expected['moment'],'Independent spring moment',floor=1e-7)
                    close(joints['spring_energy_j'],result['diagnostics']['connection_strain_energy_j'],'Spring energy ledger')
                    close(result['diagnostics']['strain_energy_j'],.5*ref['force']@ref['u'],'Full strain energy includes springs')
                    check(not result['diagnostics']['limits_exceeded'],'Illustrative elastic range')
                    statics[name,loading]=u
                    if loading=='lateral':
                        base=session.call('dynamic_baseline',dict(path='model.json',mode_count=16))
                        transform=native_expansion(base,scene);n=base['free_coordinates']
                        close(np.array(base['stiffness']).reshape(n,n),transform.T@ref['k']@transform,'Independent constrained K',floor=1e-6)
                        close(np.array(base['mass']).reshape(n,n),transform.T@ref['mass']@transform,'Independent constrained M')
                        close([m['frequency_hz'] for m in base['modes']],ref['frequencies'][:16],'Independent modal frequencies')
                        data[name]=dict(static=summary,joints=joints,modal=modal_summary(base,result),mass_kg=base['mass_kg'])
                        references[name]=(scene,ref,base,transform)
                close(statics[name,'combined'],statics[name,'vertical']+statics[name,'lateral'],'Linear superposition')
                close(statics[name,'reverse'],-statics[name,'lateral'],'Signed reversal')
            # Same topology, physical sections and mass: flexibility cannot be
            # mistaken for mass loss or an accidental change of applied load.
            for variant in ('stiff','semi','soft','hinged'):
                close(data[f'{topology}-{variant}']['mass_kg'],data[f'{topology}-rigid']['mass_kg'],'No artificial spring mass')
            sways=[data[f'{topology}-{v}']['static']['roof_mean_ux_m'] for v in VARIANTS]
            check(all(b>=a-1e-12 for a,b in zip(sways,sways[1:])),'Selected lateral sway increases with flexibility')
            # A large finite spring approaches the unmodified rigid topology.
            path=output/'model.json';path.write_bytes(encoded(model(4,braced,'lateral','rigid-limit')))
            limiting=session.solve(path);nodes={n['id']:n for n in limiting['nodes']}
            first=np.array([[nodes[f'n{l}{b}'][k] for k in ('ux_m','uy_m','rz_rad')] for l in range(3) for b in range(3)]).ravel()
            close(first,statics[f'{topology}-rigid','lateral'][:27],'Rigid spring limit',relative=.001,floor=1e-10)
            for variant in ('semi','soft'):
                name=f'{topology}-{variant}';scene6=model(6,braced,'lateral',variant);path.write_bytes(encoded(scene6))
                result6=session.solve(path);ref6=assemble(scene6)
                base6=session.call('dynamic_baseline',dict(path='model.json',mode_count=16))
                close([m['frequency_hz'] for m in base6['modes']],ref6['frequencies'][:16],'Independent fine modes')
                change=np.abs(np.array([m['frequency_hz'] for m in data[name]['modal']['modes'][:6]])/ref6['frequencies'][:6]-1)
                check(max(change)<.01,'Four-to-six frequency mesh screen')
                data[name]['first_six_mesh_change']=change.tolist()
                scene,ref,base,transform=references[name];path.write_bytes(encoded(scene));errors=[];rotation_errors=[]
                print('Transient',name,flush=True)
                for dt in (.001,.0005,.00025):
                    response=session.call('transient_probe',dict(path='model.json',dt_s=dt,steps=round(.5/dt),sample_every=5 if dt==.001 else round(.0025/dt),
                        history=pulse_history(),initial=dict(kind='zero'),damping=dict(alpha_m=1.,beta_k=0.)))
                    times=np.array([row['time_s'] for row in response['samples']]);expected=exact_pulse(ref,times)
                    actual=np.array([row['u'] for row in response['samples']])@transform.T
                    columns=[3*i+j for i in range(len(scene['nodes'])) for j in (0,1)]
                    scale=np.max(np.abs(expected[:,columns]));errors.append(float(np.max(np.abs(actual[:,columns]-expected[:,columns]))/scale))
                    jointdefs=data[name]['joints']['joints'];indices={n['id']:i for i,n in enumerate(scene['nodes'])}
                    actual_rot=np.array([actual[:,3*indices[j['beam_node']]+2]-actual[:,3*indices[j['frame_node']]+2] for j in jointdefs])
                    reference_rot=np.array([expected[:,3*indices[j['beam_node']]+2]-expected[:,3*indices[j['frame_node']]+2] for j in jointdefs])
                    rotation_errors.append(float(np.max(np.abs(actual_rot-reference_rot))/np.max(np.abs(reference_rot))))
                    check(response['maximum_step_relative_residual']<=1e-10,'Every-step dynamic residual')
                    check(response['maximum_energy_balance_error_j']<1e-8,'Dynamic energy ledger')
                    check(response['samples'][-1]['dissipated_work_j']>0,'Passive damping')
                    final=response['final_full'];full_order=response['full_order'];fields={m['id']:m for m in response['final_fields']}
                    for axis in (0,1,2):
                        nodes={n['id']:n for n in scene['nodes']}
                        direction=np.array([float(e['component']==axis) if axis<2 else
                            1. if e['component']==2 else -nodes[e['id']]['y_m'] if e['component']==0 else nodes[e['id']]['x_m']
                            for e in full_order])
                        balance=direction@(np.array(final['constraint'])+final['applied']-np.array(final['inertial'])-final['damping'])
                        check(abs(balance)<1e-6,'Dynamic whole-frame force/moment balance')
                    for joint in jointdefs:
                        leaf=joint['beam_node'];column=next(i for i,e in enumerate(full_order) if e['id']==leaf and e['component']==2)
                        frame_column=next(i for i,e in enumerate(full_order) if e['id']==joint['frame_node'] and e['component']==2)
                        member=next(m for m in scene['members'] if leaf in (m['node_a'],m['node_b']))
                        endpoint=2 if member['node_a']==leaf else 5
                        beam_moment=fields[member['id']]['elastic_end_force'][endpoint]
                        spring_moment=joint['stiffness_nm_rad']*(final['u'][column]-final['u'][frame_column])
                        balance=beam_moment+spring_moment+final['inertial'][column]+final['damping'][column]-final['applied'][column]
                        check(abs(balance)<1e-6,'Moving joint moment closure includes inertia/damping')
                check(errors[-1]<.005 and errors[-1]<errors[0]/5,'Continuous reference/timestep translation')
                check(rotation_errors[-1]<.01 and rotation_errors[-1]<rotation_errors[0]/5,'Continuous relative-joint rotation')
                traces[name]=dict(translation_errors=errors,joint_rotation_errors=rotation_errors)
        # Invalid springs refuse without disturbing an accepted static owner.
        scene=model();bad=next(c for c in scene['connections'] if c['kind']=='elastic');bad['stiffness'][2]=-1
        (output/'bad.json').write_bytes(encoded(scene));before=session.call('session_state',{})
        try:session.call('dynamic_baseline',dict(path='bad.json'))
        except Refusal:check(True,'Negative spring stiffness refused')
        else:raise AssertionError('Negative spring admitted')
        check(session.call('session_state',{})==before,'Bad spring preserves static owner')
    result=dict(passed=True,checks=checks,native=identity(binary),cases=data,transient=traces,
        scope='Eight elastic beam-to-column rotational connections; rigid brace attachments; no buckling/yield/failure')
    (output/'result.json').write_bytes(encoded(result));print('Passed',checks,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();qualify(a.binary,a.output)
