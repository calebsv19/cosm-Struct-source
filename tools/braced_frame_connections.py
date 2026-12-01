#!/usr/bin/env python3
"""Beam-to-column rotational flexibility on the existing two-storey frame.

Only model composition and diagnostics live here; every solve uses core_structural.
Brace attachments, column continuity, bases, loads, mass and damping are unchanged.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from braced_frame_assembly import model as rigid_model, static_summary, pulse_history, encoded
from ss4.native import NativeSession, identity
from ss4.dispatch import Workbench

# k_theta = ratio * E I / physical beam length. Segmentation never changes k.
STIFFNESS_SCALE_NM_RAD = 200e9 * .08 * .12**3 / 12 / 3
VARIANTS = {'rigid': None, 'stiff': 10., 'semi': 1., 'soft': .1, 'hinged': 0.}


def model(subdivisions=4, braced=True, loading='combined', variant='semi'):
    if variant not in VARIANTS and variant != 'rigid-limit':
        raise ValueError('Unknown connection variant')
    scene = rigid_model(subdivisions, braced, loading)
    if variant == 'rigid':
        return scene
    ratio = 10000. if variant == 'rigid-limit' else VARIANTS[variant]
    nodes = {n['id']: n for n in scene['nodes']}
    for level in (1, 2):
        for bay in (0, 1):
            parent = f'beam-{level}-{bay}'
            for end, index in (('a', 1), ('b', subdivisions)):
                member = next(m for m in scene['members'] if m['id']==f'{parent}-e{index}')
                original = member[f'node_{end}']
                leaf = f'{parent}-{end}'
                scene['nodes'].append(dict(nodes[original], id=leaf))
                member[f'node_{end}'] = leaf
                scene['connections'].append(dict(id=f'{leaf}-tie', node_a=original, node_b=leaf,
                    kind='pinned', dof_mask=3, stiffness=[0]*6))
                if ratio:
                    scene['connections'].append(dict(id=f'{leaf}-rot', node_a=original, node_b=leaf,
                        kind='elastic', dof_mask=4, stiffness=[0,0,ratio*STIFFNESS_SCALE_NM_RAD,0,0,0]))
    return scene


def joint_summary(scene, result):
    nodes={n['id']:n for n in result['nodes']}
    fields={m['id']:m for m in result['members']}
    connections={c['id']:c for c in result['connections']}
    joints=[]
    for tie in scene['connections']:
        if not tie['id'].endswith('-tie'):
            continue
        a,b=nodes[tie['node_a']],nodes[tie['node_b']]
        spring=next((c for c in scene['connections'] if c['id']==tie['id'][:-3]+'rot'),None)
        stiffness=spring['stiffness'][2] if spring else 0.
        relative=b['rz_rad']-a['rz_rad']
        moment=connections[spring['id']]['force_on_a'][2] if spring else 0.
        member=next(m for m in scene['members'] if tie['node_b'] in (m['node_a'],m['node_b']))
        endpoint=2 if member['node_a']==tie['node_b'] else 5
        joints.append(dict(id=tie['id'][:-4], frame_node=tie['node_a'], beam_node=tie['node_b'],
            relative_rotation_rad=relative, moment_on_frame_nm=moment, stiffness_nm_rad=stiffness,
            beam_end_moment_nm=fields[member['id']]['end_forces'][endpoint],
            static_moment_closure_nm=moment+fields[member['id']]['end_forces'][endpoint],
            translation_gap_m=max(abs(a['ux_m']-b['ux_m']),abs(a['uy_m']-b['uy_m'])),
            spring_energy_j=.5*stiffness*relative*relative))
    return dict(joints=joints, spring_energy_j=sum(j['spring_energy_j'] for j in joints),
                scope='Elastic rotation springs; static beam-end moment closure; no yielding or joint inertia')


def modal_summary(base, static):
    nodes={n['id']:n for n in static['nodes']}
    force=base['reduced_force']
    compliance=sum(f*nodes[e['id']][('ux_m','uy_m','rz_rad')[e['component']]] for f,e in zip(force,base['free_order']))
    modes=[]
    for i,mode in enumerate(base['modes']):
        gamma=sum(f*v for f,v in zip(force,mode['reduced_vector']))
        modes.append(dict(mode=i+1, frequency_hz=mode['frequency_hz'],
                          lateral_compliance_share=gamma*gamma/mode['eigenvalue']/compliance))
    return dict(modes=modes, reported_compliance_share=sum(m['lateral_compliance_share'] for m in modes),
                labels='Sorted frequencies, not tracked mode identities; compliance shares depend on this lateral load')


def write_report(workspace, summary):
    lines=['# Connection flexibility on the two-storey frame', '',
      'Eight beam-to-column rotational joints vary. Their translations are exact ties. '
      'The four brace attachments remain rigid; bases and continuous columns are unchanged.', '',
      'Joint stiffness uses k = ratio × EI / L with the physical 3 m beam length, '
      'not the length of a mesh element. EI/L = 768000 N m/rad.', '',
      '| Topology | Joints | Mean static roof sway (mm) | Peak positive dynamic ux (mm) |',
      '| --- | --- | ---: | ---: |']
    for topology in ('braced','unbraced'):
        for variant in VARIANTS:
            name=f'{topology}-{variant}'
            peak=summary['dynamic'].get(name,{}).get('governing',{}).get('u_0',{}).get('maximum',{}).get('value')
            lines.append(f'| {topology} | {variant} | {summary["static"][name+"-lateral"]["roof_mean_ux_m"]*1000:.6f} | '
                         +(f'{peak*1000:.6f}' if peak is not None else 'not run')+' |')
    lines+=['', 'The dynamic columns use the same 0–0.24 s lateral pulse, rest initial state, '
            'dt=0.5 ms, alpha=1/s and one-second duration as the rigid baseline. '
            'Vertical loads remain a separate linear static case. All-tick extrema are authoritative; '
            'CSV traces contain only retained samples.', '',
            'See static-summary.json for all three story-cut balances, joint-summary.json for rotations, '
            'moment closure and spring energy, and modal-summary.json for mode/load participation. '
            'A mode number alone is not a cross-configuration mode identity.', '',
            '## Limits', '']+[f'- {s}' for s in summary['limits']]
    (workspace/'REPORT.md').write_text('\n'.join(lines)+'\n')


def run(binary, workspace):
    workspace=Path(workspace).resolve()
    workspace.mkdir(parents=True,exist_ok=False)
    (workspace/'models').mkdir()
    results,statics,joints,modal,bases={},{},{},{},{}
    with NativeSession(binary,workspace) as session:
        for braced in (True,False):
            topology='braced' if braced else 'unbraced'
            for variant in VARIANTS:
                name=f'{topology}-{variant}'
                for loading in ('vertical','lateral','combined'):
                    scene=model(4,braced,loading,variant)
                    path=workspace/'models'/f'{name}-{loading}.json'
                    path.write_bytes(encoded(scene));result=session.solve(path)
                    key=f'{name}-{loading}';results[key]=result
                    statics[key]=static_summary(scene,result);joints[key]=joint_summary(scene,result)
                base=session.call('dynamic_baseline',dict(path=f'models/{name}-lateral.json',mode_count=16))
                bases[name]=base;modal[name]=modal_summary(base,results[f'{name}-lateral'])
    for filename,value in [('static-results',results),('static-summary',statics),('joint-summary',joints),('modal-summary',modal)]:
        (workspace/f'{filename}.json').write_bytes(encoded(value))
    wb=Workbench(workspace,binary);dynamic={}
    for topology in ('braced','unbraced'):
        for variant in ('rigid','semi','soft'):
            name=f'{topology}-{variant}';path=f'models/{name}-lateral.json'
            request=dict(schema='structural_sim_dynamic_run_v1',request_id=name,model_path=path,
                model_sha256=hashlib.sha256((workspace/path).read_bytes()).hexdigest(),
                config=dict(period=dict(numerator=1,denominator=2000),steps=2000,initial=dict(kind='zero'),
                            history=pulse_history(),damping=dict(alpha_m=1.,beta_k=0.)),
                sample_every=20,segment_steps=64)
            req=f'{name}.json';(workspace/req).write_bytes(encoded(request))
            print(f'{name}: static complete; 2000 dynamic ticks',flush=True)
            wb.execute('validate_dynamic',dict(path=req));saved=wb.execute('run_dynamic',dict(path=req))
            if saved['status']!='completed':
                raise RuntimeError(f'{name} stopped: {saved["status"]}')
            history=wb.execute('read_dynamic_history',dict(request_id=name,attempt_id='initial'))
            base=bases[name]
            def full_value(state,node,component):
                full=next(i for i,e in enumerate(base['full_order']) if e['id']==node and e['component']==component)
                return sum(value*state['u'][int(index)] for index,value in base['expansion'][full])
            # Dynamic joint moments are constitutive k*relative_rotation. Unlike static
            # closure, elastic member end moments alone do not balance at a moving joint.
            joint_defs=joints[name+'-lateral']['joints']
            with (workspace/f'{name}-response.csv').open('w',newline='') as file:
                writer=csv.writer(file);writer.writerow(['tick','time_s','roof_left_ux_m','max_joint_relative_rotation_rad','max_abs_joint_moment_nm'])
                for frame in history['frames']:
                    state=frame['state']
                    rotations=[full_value(state,j['beam_node'],2)-full_value(state,j['frame_node'],2) for j in joint_defs]
                    writer.writerow([state['tick'],state['time_s'],full_value(state,'n20',0),
                        max(map(abs,rotations),default=0.),max((abs(j['stiffness_nm_rad']*r) for j,r in zip(joint_defs,rotations)),default=0.)])
            dynamic[name]=dict(status=saved['status'],accepted_tick=saved['accepted_tick'],
                               governing=saved['governing'],head_sha256=saved['head_sha256'])
            if joint_defs:
                stiffnesses={j['stiffness_nm_rad'] for j in joint_defs}
                if len(stiffnesses)!=1 or next(iter(stiffnesses))<=0:
                    raise ValueError('Joint envelope conversion requires one common positive stiffness')
                stiffness=next(iter(stiffnesses))
                moments=saved['governing']['joint_force_2']
                dynamic[name]['relative_joint_rotation_extrema']=dict(
                    scope='All eight equal-stiffness springs, every accepted tick; derived from constitutive M=k*delta_theta',
                    stiffness_nm_rad=stiffness,
                    **{key:dict(value, value=value['value']/stiffness) for key,value in moments.items()})
    summary=dict(schema='structural_sim_frame_connections_summary_v1',native=identity(binary),
        scenario_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        static=statics,joints=joints,modal=modal,dynamic=dynamic,
        stiffness_scale_nm_rad=STIFFNESS_SCALE_NM_RAD,ratios=VARIANTS,
        limits=['Only eight beam-to-column rotational joints vary; brace attachments and bases remain rigid',
                'Translations are exact ties, without slip or opening; springs are elastic and massless',
                'Linear small-displacement bilateral beams; no buckling, geometric stiffness, yield or fracture',
                'Assigned material/damping; self-mass only, no floors or payloads',
                'Pulse scales lateral loads; 6 kN vertical loading is a separate static case, body gravity zero'])
    (workspace/'summary.json').write_bytes(encoded(summary));write_report(workspace,summary)
    return summary


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--native',type=Path,required=True)
    parser.add_argument('--workspace',type=Path,required=True,help='Fresh output directory; must not exist')
    args=parser.parse_args();run(args.native,args.workspace)
